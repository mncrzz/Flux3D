#include "project/ProjectManager.h"
#include "scene/World.h"
#include "scripting/LuaEngine.h"
#include "renderer/RenderSystem.h"
#include "camera.h"
#include <iomanip>

#include <algorithm>
#include <chrono>
#include <unordered_map>
#include <unordered_set>
#include <iterator>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace fs = std::filesystem;

namespace Flux {

namespace {
bool validLeaf(const std::string& value){
    return !value.empty() && value!="." && value!=".." &&
        value.find_first_of("\\/:\t\n\r*?\"<>|")==std::string::npos &&
        value.back()!=' ' && value.back()!='.';
}
bool replaceFile(const fs::path& from,const fs::path& to){
#ifdef _WIN32
    return MoveFileExW(from.c_str(),to.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH)!=0;
#else
    std::error_code ec;
    fs::rename(from,to,ec);
    return !ec;
#endif
}
}

namespace {

std::string toLowerAscii(std::string s) {
    for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

#ifdef _WIN32
std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return L"";
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    if (n <= 0) return L"";
    std::wstring w(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), &w[0], n);
    return w;
}

bool embedIcoIntoExe(const std::string& exePath, const std::string& icoPath, std::string& outErr) {
    std::ifstream in(fs::u8path(icoPath), std::ios::binary | std::ios::ate);
    if (!in.is_open()) {
        outErr = "Cannot open ICO file: " + icoPath;
        return false;
    }
    std::streamsize fileSize = in.tellg();
    if (fileSize < 22) {
        outErr = "Invalid ICO header.";
        return false;
    }
    in.seekg(0, std::ios::beg);
    std::vector<uint8_t> ico(static_cast<size_t>(fileSize));
    if (!in.read(reinterpret_cast<char*>(ico.data()), fileSize)) {
        outErr = "Failed to read ICO bytes.";
        return false;
    }

    auto readU16 = [&](size_t off) -> uint16_t {
        return static_cast<uint16_t>(ico[off]) | (static_cast<uint16_t>(ico[off + 1]) << 8);
    };
    auto readU32 = [&](size_t off) -> uint32_t {
        return static_cast<uint32_t>(ico[off]) |
               (static_cast<uint32_t>(ico[off + 1]) << 8) |
               (static_cast<uint32_t>(ico[off + 2]) << 16) |
               (static_cast<uint32_t>(ico[off + 3]) << 24);
    };

    uint16_t reserved = readU16(0);
    uint16_t type = readU16(2);
    uint16_t count = readU16(4);
    if (reserved != 0 || type != 1 || count == 0 || ico.size() < 6 + static_cast<size_t>(count) * 16) {
        outErr = "Unsupported or corrupted .ico file.";
        return false;
    }

#pragma pack(push, 1)
    struct GRPICONDIRENTRY {
        uint8_t bWidth;
        uint8_t bHeight;
        uint8_t bColorCount;
        uint8_t bReserved;
        uint16_t wPlanes;
        uint16_t wBitCount;
        uint32_t dwBytesInRes;
        uint16_t nId;
    };
#pragma pack(pop)

    std::wstring wExe = utf8ToWide(exePath);
    HANDLE hUpdate = BeginUpdateResourceW(wExe.c_str(), FALSE);
    if (!hUpdate) {
        outErr = "BeginUpdateResourceW failed on built exe.";
        return false;
    }

    std::vector<uint8_t> grpBuf(6 + static_cast<size_t>(count) * sizeof(GRPICONDIRENTRY), 0);
    // GRPICONDIR header: 0, 1, count
    grpBuf[0] = 0; grpBuf[1] = 0;
    grpBuf[2] = 1; grpBuf[3] = 0;
    grpBuf[4] = static_cast<uint8_t>(count & 0xFF);
    grpBuf[5] = static_cast<uint8_t>((count >> 8) & 0xFF);

    for (uint16_t i = 0; i < count; ++i) {
        size_t dirOff = 6 + static_cast<size_t>(i) * 16;
        uint32_t imgBytes = readU32(dirOff + 8);
        uint32_t imgOffset = readU32(dirOff + 12);
        if (static_cast<size_t>(imgOffset) + imgBytes > ico.size()) {
            EndUpdateResourceW(hUpdate, TRUE);
            outErr = "Corrupted ICO entry offset.";
            return false;
        }
        uint16_t iconId = static_cast<uint16_t>(i + 1);
        if (!UpdateResourceW(hUpdate, MAKEINTRESOURCEW(3), MAKEINTRESOURCEW(iconId), 0,
                             ico.data() + imgOffset, imgBytes)) {
            EndUpdateResourceW(hUpdate, TRUE);
            outErr = "UpdateResourceW(RT_ICON) failed.";
            return false;
        }
        GRPICONDIRENTRY entry{};
        entry.bWidth = ico[dirOff + 0];
        entry.bHeight = ico[dirOff + 1];
        entry.bColorCount = ico[dirOff + 2];
        entry.bReserved = ico[dirOff + 3];
        entry.wPlanes = readU16(dirOff + 4);
        entry.wBitCount = readU16(dirOff + 6);
        entry.dwBytesInRes = imgBytes;
        entry.nId = iconId;
        std::memcpy(grpBuf.data() + 6 + static_cast<size_t>(i) * sizeof(GRPICONDIRENTRY), &entry, sizeof(entry));
    }

    if (!UpdateResourceW(hUpdate, MAKEINTRESOURCEW(14), MAKEINTRESOURCEW(101), 0,
                         grpBuf.data(), static_cast<DWORD>(grpBuf.size()))) {
        EndUpdateResourceW(hUpdate, TRUE);
        outErr = "UpdateResourceW(RT_GROUP_ICON) failed.";
        return false;
    }
    if (!EndUpdateResourceW(hUpdate, FALSE)) {
        outErr = "EndUpdateResourceW failed.";
        return false;
    }
    return true;
}
#endif

} // namespace

std::vector<std::string> ProjectManager::listProjects(const std::string& baseDir) {
    std::vector<std::string> res;
    fs::path p = fs::u8path(baseDir);
    if (!fs::exists(p) || !fs::is_directory(p)) return res;
    for (const auto& entry : fs::directory_iterator(p)) {
        if (entry.is_directory() && fs::exists(entry.path() / "project.fluxproj")) {
            res.push_back(entry.path().filename().u8string());
        }
    }
    std::sort(res.begin(), res.end());
    return res;
}

std::string ProjectManager::getScriptsDir() const { return current.rootDir + "/Assets/Scripts"; }
std::string ProjectManager::getShadersDir() const { return current.rootDir + "/Assets/Shaders"; }
std::string ProjectManager::getScenesDir() const { return current.rootDir + "/Assets/Scenes"; }
std::string ProjectManager::getModelsDir() const { return current.rootDir + "/Assets/Models"; }
std::string ProjectManager::getTexturesDir() const { return current.rootDir + "/Assets/Textures"; }
std::string ProjectManager::getPrefabsDir() const { return current.rootDir + "/Assets/Prefabs"; }
std::string ProjectManager::getBuildsDir() const { return current.rootDir + "/Builds"; }

bool ProjectManager::createProject(const std::string& name, const std::string& baseDir) {
    if(!validLeaf(name) || fs::exists(fs::u8path(baseDir)/fs::u8path(name)))return false;
    const auto previous=current;
    current.name = name;
    current.rootDir = baseDir + "/" + name;
    current.activeScene = "Main.fluxscene";

    std::error_code ec;
    fs::create_directories(fs::u8path(getScriptsDir()), ec);
    fs::create_directories(fs::u8path(getShadersDir()), ec);
    fs::create_directories(fs::u8path(current.rootDir+"/Assets/Materials"),ec);
    fs::create_directories(fs::u8path(getScenesDir()), ec);
    fs::create_directories(fs::u8path(getModelsDir()), ec);
    fs::create_directories(fs::u8path(getTexturesDir()), ec);
    fs::create_directories(fs::u8path(getPrefabsDir()), ec);
    fs::create_directories(fs::u8path(getBuildsDir()), ec);
    if (ec){current=previous;return false;}

    std::ofstream proj(fs::u8path(current.rootDir + "/project.fluxproj"), std::ios::binary);
    proj << "name=" << current.name << "\n";
    proj << "activeScene=" << current.activeScene << "\n";
    proj.close();
    if(!proj){current=previous;return false;}

    return true;
}

bool ProjectManager::openProject(const std::string& projectDir) {
    std::string projFile = projectDir + "/project.fluxproj";
    if (!fs::exists(fs::u8path(projFile))) return false;

    ProjectInfo next;
    next.rootDir = projectDir;
    std::ifstream in(fs::u8path(projFile), std::ios::binary);
    if(!in)return false;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);
        std::string v = line.substr(eq + 1);
        if (k == "name") next.name = v;
        else if (k == "activeScene") next.activeScene = v;
    }
    if(in.bad() || next.name.empty() || !validLeaf(next.activeScene))return false;
    current=std::move(next);
    return true;
}

void SceneView::apply(Camera& camera) const {
    auto speed=camera.MovementSpeed;
    camera=Camera(eye,{0,1,0},yaw,pitch);
    camera.Zoom=fov;camera.MovementSpeed=speed;
}
std::vector<SceneView> ProjectManager::sceneViews()const{
    std::vector<SceneView> views;
    const auto name=fs::u8path(current.activeScene).stem().u8string();
    std::ifstream in(fs::u8path(current.rootDir+"/Settings/"+name+".views"));
    in.imbue(std::locale::classic());
    SceneView v;
    while(views.size()<48 && in>>std::quoted(v.name)>>v.eye.x>>v.eye.y>>v.eye.z>>v.yaw>>v.pitch>>v.fov){
        if(!v.name.empty() && std::isfinite(glm::length(v.eye)) && std::isfinite(v.yaw) &&
            std::abs(v.pitch)<=89 && v.fov>=15 && v.fov<=115)views.push_back(v);
    }
    return views;
}
bool ProjectManager::saveViews(const std::vector<SceneView>& views)const{
    if(views.size()>48 || current.rootDir.empty())return false;
    std::ostringstream data;
    data.imbue(std::locale::classic());
    data<<std::setprecision(9);
    for(auto& v:views)
        data<<std::quoted(v.name)<<' '<<v.eye.x<<' '<<v.eye.y<<' '<<v.eye.z<<' '
            <<v.yaw<<' '<<v.pitch<<' '<<v.fov<<'\n';
    auto name=fs::u8path(current.activeScene).stem().u8string();
    return saveText(current.rootDir+"/Settings/"+name+".views",data.str());
}
void ProjectManager::initialView(Camera& camera,const RenderSettings& settings)const{
    auto views=sceneViews();
    camera=Camera(glm::vec3(0,3.5f,14.f));
    if(settings.skyMode==2){
        camera=Camera({4.3f,3.3f,8.1f},{0,1,0},-118.f,-12.f);
        camera.MovementSpeed=5.f;
    }
    if(!views.empty())views.front().apply(camera);
}
bool ProjectManager::ensureDefaultProject() {
    const std::string path=std::string(workspace)+"/Studio";
    return openProject(path) || createProject("Studio");
}

bool ProjectManager::saveText(const std::string& path,const std::string& text,bool allowReplace){
    const auto dest=fs::u8path(path);
    if(!validLeaf(dest.filename().u8string()))return false;
    std::error_code ec;
    if(!dest.parent_path().empty())fs::create_directories(dest.parent_path(),ec);
    if(ec || (!allowReplace && fs::exists(dest,ec)))return false;
    auto scratch=dest;
    scratch+=".writing-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    std::ofstream out(scratch,std::ios::binary);
    out.write(text.data(),std::streamsize(text.size()));
    out.close();
    if(out){
        if(allowReplace && replaceFile(scratch,dest))return true;
        if(!allowReplace){
            fs::copy_file(scratch,dest,fs::copy_options::none,ec);
            if(!ec){fs::remove(scratch,ec);return true;}
        }
    }
    fs::remove(scratch,ec);return false;
}

bool ProjectManager::importAsset(const std::string& source,AssetKind kind,std::string& destination,std::string& error)const try {
    auto from=fs::absolute(fs::u8path(source)).lexically_normal();
    if(!fs::is_regular_file(from))throw std::runtime_error("Select a file to import");
    auto folder=fs::u8path(kind==AssetKind::Model?getModelsDir():
                          kind==AssetKind::Texture?getTexturesDir():current.rootDir+"/Assets/Audio");
    std::vector<std::string> files{from.filename().u8string()};
    if(kind==AssetKind::Model)files=RenderSystem::modelFiles(from.u8string());
    std::vector<fs::path> pending;
    for(const auto& file:files){
        auto rel=fs::u8path(file);
        auto src=from.parent_path()/rel,dst=folder/rel;
        if(!fs::exists(dst)){
            pending.push_back(rel);
            continue;
        }
        if(fs::equivalent(src,dst))continue;
        std::ifstream a(src,std::ios::binary),b(dst,std::ios::binary);
        if(!a || !b || fs::file_size(src)!=fs::file_size(dst) ||
           !std::equal(std::istreambuf_iterator<char>(a),std::istreambuf_iterator<char>(),
                       std::istreambuf_iterator<char>(b),std::istreambuf_iterator<char>()))
            throw std::runtime_error("Name already in use: "+file);
    }
    for(const auto& rel:pending){
        fs::create_directories((folder/rel).parent_path());
        fs::copy_file(from.parent_path()/rel,folder/rel);
    }
    destination=(folder/from.filename()).generic_u8string();
    return true;
}catch(const std::exception& e){
    error=e.what();
    return false;
}

bool ProjectManager::createNewScript(const std::string& fileName, const std::string& content) {
    if(!validLeaf(fileName) || fs::u8path(fileName).extension()!=".lua")return false;
    auto body=content.empty()?"function onStart(self)\nend\n\nfunction onUpdate(self, dt)\nend\n":content;
    return saveText(getScriptsDir()+"/"+fileName,body,false);
}

std::vector<std::string> ProjectManager::listAssets(const std::string& subDir) const {
    std::vector<std::string> files;
    std::string dir = current.rootDir + "/Assets/" + subDir;
    fs::path dirPath = fs::u8path(dir);
    if (!fs::exists(dirPath)) return files;
    for (const auto& entry : fs::directory_iterator(dirPath)) {
        if (entry.is_regular_file() && entry.path().filename().u8string().find(".writing-")==std::string::npos) {
            files.push_back(entry.path().filename().u8string());
        }
    }
    std::sort(files.begin(),files.end());
    return files;
}

// Serialized project assets stay relocatable when a project or a player build moves.
static std::string portableAsset(const std::string& value,const std::string& root){
    if(value.empty())return {};
    auto file=fs::absolute(fs::u8path(value)).lexically_normal();
    auto base=fs::absolute(fs::u8path(root)/"Assets").lexically_normal();
    auto rel=file.lexically_relative(base);
    if(rel.empty() || *rel.begin()=="..")return value;
    return "Assets/"+rel.generic_u8string();
}
static void resolveAsset(std::string& value,const std::string& root){
    if(value.empty())return;
    auto path=fs::u8path(value).generic_u8string();
    auto old=path.find("/Assets/");
    if(old!=std::string::npos && (path.rfind("../Projects/",0)==0 || path.rfind("Projects/",0)==0))
        path.erase(0,old+1);
    if(path.rfind("Assets/",0)==0)value=(fs::u8path(root)/fs::u8path(path)).lexically_normal().generic_u8string();
}
static void resolveObject(SceneObject& item,const std::string& root){
    for(auto* path:{&item.mesh.modelPath,&item.mesh.texturePath,&item.mesh.normalMapPath,
                   &item.mesh.roughnessMapPath,&item.audio.clipPath,&item.ui.texturePath,&item.particles.texturePath})
        resolveAsset(*path,root);
}

static void writeSingleObject(std::ostream& out,const SceneObject& obj,const std::string& root) {
    auto writeVec3 = [&](const char* k, const glm::vec3& v) {
        out << k << "=" << v.x << " " << v.y << " " << v.z << "\n";
    };
    out << "[OBJECT]\n";
    out << "id=" << obj.id << "\n";
    out << "parentId=" << obj.parentId << "\n";
    out << "name=" << obj.name << "\n";
    out << "active=" << (obj.active ? 1 : 0) << "\n";
    writeVec3("pos", obj.position);
    writeVec3("rot", obj.rotation);
    writeVec3("scale", obj.scale);
    out << "meshEnabled=" << (obj.mesh.enabled ? 1 : 0) << "\n";
    out << "shape=" << static_cast<int>(obj.mesh.shape) << "\n";
    if(!obj.mesh.libraryCollision)out<<"libraryCollision=0\n";
    if (obj.mesh.part) out << "part=" << obj.mesh.part << "\n";
    if (!obj.mesh.materialOverride.empty()) out << "pbrOverride=" << obj.mesh.materialOverride << "\n";
    if(!obj.mesh.materialGraph.empty())out<<"materialGraph="<<obj.mesh.materialGraph<<"\n";
    // The usual library instance has no runtime components. Preserve a small,
    // readable scene record, falling through for any user-added components.
    if (obj.mesh.shape == ObjectShape::SetPiece && !obj.rigidbody.enabled &&
        !obj.collider.enabled && !obj.softbody.enabled && !obj.character.enabled &&
        !obj.light.enabled && !obj.camera.enabled && !obj.script.enabled && !obj.audio.enabled &&
        !obj.forceField.enabled && !obj.ui.enabled && !obj.joint.enabled && !obj.particles.enabled &&
        obj.mesh.texturePath.empty() && obj.mesh.normalMapPath.empty() && obj.mesh.roughnessMapPath.empty()) {
        writeVec3("albedo", obj.mesh.albedo);
        out << "castsShadow=" << int(obj.mesh.castsShadow) << "\ncolEnabled=0\n";
        out << "uvTiling=" << obj.mesh.uvTiling.x << " " << obj.mesh.uvTiling.y << "\n";
        return;
    }
    out << "modelPath=" << portableAsset(obj.mesh.modelPath,root) << "\n";
    out << "texturePath=" << portableAsset(obj.mesh.texturePath,root) << "\n";
    out << "normalMapPath=" << portableAsset(obj.mesh.normalMapPath,root) << "\n";
    out << "roughnessMapPath=" << portableAsset(obj.mesh.roughnessMapPath,root) << "\n";
    out << "uvTiling=" << obj.mesh.uvTiling.x << " " << obj.mesh.uvTiling.y << "\n";
    writeVec3("albedo", obj.mesh.albedo);
    out << "roughness=" << obj.mesh.roughness << "\n";
    out << "metallic=" << obj.mesh.metallic << "\n";
    writeVec3("emissionColor", obj.mesh.emissionColor);
    out << "emissionStrength=" << obj.mesh.emissionStrength << "\n";
    out << "castsShadow=" << (obj.mesh.castsShadow ? 1 : 0) << "\n";
    // Collider
    out << "colEnabled=" << (obj.collider.enabled ? 1 : 0) << "\n";
    out << "colShape=" << static_cast<int>(obj.collider.shape) << "\n";
    writeVec3("colSize", obj.collider.size);
    out << "colRadius=" << obj.collider.radius << "\n";
    out << "colHeight=" << obj.collider.height << "\n";
    writeVec3("colCenter", obj.collider.center);
    out << "colTrigger=" << (obj.collider.isTrigger ? 1 : 0) << "\n";
    out << "colConvex=" << (obj.collider.isConvex ? 1 : 0) << "\n";
    // Rigidbody
    out << "rbEnabled=" << (obj.rigidbody.enabled ? 1 : 0) << "\n";
    out << "mass=" << obj.rigidbody.mass << "\n";
    out << "friction=" << obj.rigidbody.friction << "\n";
    out << "restitution=" << obj.rigidbody.restitution << "\n";
    out << "linDamp=" << obj.rigidbody.linearDamping << "\n";
    out << "angDamp=" << obj.rigidbody.angularDamping << "\n";
    out<<"rbGravityScale="<<obj.rigidbody.gravityScale<<"\n";
    out<<"rbCCD="<<int(obj.rigidbody.continuous)<<"\n";
    out<<"charHeight="<<obj.character.height<<"\n";
    out<<"charRadius="<<obj.character.radius<<"\n";
    out<<"charSlope="<<obj.character.slopeLimit<<"\n";
    out<<"charStep="<<obj.character.stepHeight<<"\n";
    out<<"charGrace="<<obj.character.groundGrace<<"\n";
    out<<"charBuffer="<<obj.character.jumpBuffer<<"\n";
    out << "kinematic=" << (obj.rigidbody.isKinematic ? 1 : 0) << "\n";
    out << "freezeX=" << (obj.rigidbody.freezeRotationX ? 1 : 0) << "\n";
    out << "freezeY=" << (obj.rigidbody.freezeRotationY ? 1 : 0) << "\n";
    out << "freezeZ=" << (obj.rigidbody.freezeRotationZ ? 1 : 0) << "\n";
    // Audio
    out << "audEnabled=" << (obj.audio.enabled ? 1 : 0) << "\n";
    out << "audClip=" << portableAsset(obj.audio.clipPath,root) << "\n";
    out << "audVol=" << obj.audio.volume << "\n";
    out << "audPitch=" << obj.audio.pitch << "\n";
    out << "audLoop=" << (obj.audio.loop ? 1 : 0) << "\n";
    out << "aud3D=" << (obj.audio.is3D ? 1 : 0) << "\n";
    // Particles
    out << "partEnabled=" << (obj.particles.enabled ? 1 : 0) << "\n";
    out << "partRate=" << obj.particles.emissionRate << "\n";
    out << "partLife=" << obj.particles.lifetime << "\n";
    writeVec3("partStartCol", obj.particles.startColor);
    writeVec3("partEndCol", obj.particles.endColor);
    out << "partStartSz=" << obj.particles.startSize << "\n";
    out << "partEndSz=" << obj.particles.endSize << "\n";
    out << "partTex=" << portableAsset(obj.particles.texturePath,root) << "\n";
    out << "scriptEnabled=" << (obj.script.enabled ? 1 : 0) << "\n";
    out << "scriptPath=" << obj.script.scriptPath << "\n";
    out << "camEnabled=" << (obj.camera.enabled ? 1 : 0) << "\n";
    out << "camMain=" << (obj.camera.isMainCamera ? 1 : 0) << "\n";
    out << "camOrtho=" << (obj.camera.orthographic ? 1 : 0) << "\n";
    out << "camOrthoSz=" << obj.camera.orthoSize << "\n";
    out << "camFov=" << obj.camera.fov << "\n";
    out << "camNear=" << obj.camera.nearPlane << "\n";
    out << "camFar=" << obj.camera.farPlane << "\n";
    out << "camSens=" << obj.camera.mouseSensitivity << "\n";
    out << "camRoll=" << obj.camera.roll << "\n";
    out << "camSmooth=" << obj.camera.smoothFollow << "\n";
    out << "camShake=" << obj.camera.shakeIntensity << "\n";
    out << "camShakeDecay=" << obj.camera.shakeDecay << "\n";
    out << "camPreviewFx=" << (obj.camera.previewInEditor ? 1 : 0) << "\n";
    for (const auto& fx : obj.camera.effects) {
        out << "camEffect=" << static_cast<int>(fx.type) << " " << (fx.enabled ? 1 : 0) << " "
            << fx.intensity << " " << fx.param1 << " " << fx.param2 << " "
            << fx.color.r << " " << fx.color.g << " " << fx.color.b << "\n";
    }
    out << "charEnabled=" << (obj.character.enabled ? 1 : 0) << "\n";
    out << "charSpeed=" << obj.character.moveSpeed << "\n";
    out << "charJump=" << obj.character.jumpForce << "\n";
    out << "charGrav=" << obj.character.gravity << "\n";
    out << "charCanGrab=" << (obj.character.canGrab ? 1 : 0) << "\n";
    out << "charGrabRange=" << obj.character.grabRange << "\n";
    out << "charGrabDist=" << obj.character.grabDistance << "\n";
    out << "charThrowForce=" << obj.character.throwForce << "\n";
    out << "charTools=" << (obj.character.physicsToolsEnabled ? 1 : 0) << "\n";
    out << "sbEnabled=" << (obj.softbody.enabled ? 1 : 0) << "\n";
    if (obj.softbody.enabled) {
        out << "sbShape=" << static_cast<int>(obj.softbody.shape) << "\n";
        out << "sbRes=" << obj.softbody.resolution << "\n";
        out << "sbMass=" << obj.softbody.mass << "\n";
        out << "sbStiff=" << obj.softbody.stiffness << "\n";
        out << "sbPose=" << obj.softbody.poseMatch << "\n";
        out << "sbVol=" << obj.softbody.volumePreserve << "\n";
        out << "sbPress=" << obj.softbody.pressure << "\n";
        out << "sbDamp=" << obj.softbody.damping << "\n";
        out << "sbFric=" << obj.softbody.friction << "\n";
        out << "sbOpac=" << obj.softbody.opacity << "\n";
        out << "sbSss=" << obj.softbody.sssStrength << "\n";
        out << "sbPin=" << obj.softbody.pinMode << "\n";
        out << "sbSelf=" << (obj.softbody.selfCollision ? 1 : 0) << "\n";
    }
    out << "ffEnabled=" << (obj.forceField.enabled ? 1 : 0) << "\n";
    if (obj.forceField.enabled) {
        out << "ffType=" << static_cast<int>(obj.forceField.type) << "\n";
        out << "ffStr=" << obj.forceField.strength << "\n";
        out << "ffRad=" << obj.forceField.radius << "\n";
        writeVec3("ffDir", obj.forceField.direction);
        out << "ffSoft=" << (obj.forceField.affectSoftBodies ? 1 : 0) << "\n";
        out << "ffRigid=" << (obj.forceField.affectRigidBodies ? 1 : 0) << "\n";
        out << "ffChar=" << (obj.forceField.affectCharacter ? 1 : 0) << "\n";
    }
    out << "jointEnabled=" << (obj.joint.enabled ? 1 : 0) << "\n";
    if (obj.joint.enabled) {
        out << "jointType=" << static_cast<int>(obj.joint.type) << "\n";
        out << "jointTarget=" << obj.joint.connectedObjectId << "\n";
        writeVec3("jointAnchor", obj.joint.anchor);
        writeVec3("jointConnAnchor", obj.joint.connectedAnchor);
        writeVec3("jointAxis", obj.joint.axis);
        out << "jointLimits=" << obj.joint.limitLow << " " << obj.joint.limitHigh << " " << obj.joint.twistLimit << "\n";
        out << "jointDisableCol=" << (obj.joint.disableCollision ? 1 : 0) << "\n";
    }
    out << "uiEnabled=" << (obj.ui.enabled ? 1 : 0) << "\n";
    if (obj.ui.enabled) {
        auto encodeNl = [](const std::string& s) {
            std::string res;
            res.reserve(s.size());
            for (char ch : s) {
                if (ch == '\n') res += "\\n";
                else if (ch != '\r') res += ch;
            }
            return res;
        };
        out << "uiType=" << static_cast<int>(obj.ui.type) << "\n";
        out << "uiAnchor=" << static_cast<int>(obj.ui.anchor) << "\n";
        out << "uiAlign=" << static_cast<int>(obj.ui.textAlign) << "\n";
        out << "uiPos=" << obj.ui.pos.x << " " << obj.ui.pos.y << "\n";
        out << "uiSize=" << obj.ui.size.x << " " << obj.ui.size.y << "\n";
        out << "uiVis=" << (obj.ui.visible ? 1 : 0) << "\n";
        out << "uiText=" << encodeNl(obj.ui.text) << "\n";
        out << "uiTex=" << portableAsset(obj.ui.texturePath,root) << "\n";
        out << "uiFontSz=" << obj.ui.fontSize << "\n";
        out << "uiBgCol=" << obj.ui.bgColor.r << " " << obj.ui.bgColor.g << " " << obj.ui.bgColor.b << " " << obj.ui.bgColor.a << "\n";
        out << "uiTxtCol=" << obj.ui.textColor.r << " " << obj.ui.textColor.g << " " << obj.ui.textColor.b << " " << obj.ui.textColor.a << "\n";
        out << "uiFillCol=" << obj.ui.fillColor.r << " " << obj.ui.fillColor.g << " " << obj.ui.fillColor.b << " " << obj.ui.fillColor.a << "\n";
        out << "uiBdrCol=" << obj.ui.borderColor.r << " " << obj.ui.borderColor.g << " " << obj.ui.borderColor.b << " " << obj.ui.borderColor.a << "\n";
        out << "uiBdrW=" << obj.ui.borderWidth << "\n";
        out << "uiRadius=" << obj.ui.cornerRadius << "\n";
        out << "uiVal=" << obj.ui.value << "\n";
        out << "uiZ=" << obj.ui.zOrder << "\n";
    }
    out << "lightEnabled=" << (obj.light.enabled ? 1 : 0) << "\n";
    out << "lightType=" << static_cast<int>(obj.light.type) << "\n";
    writeVec3("lightCompCol", obj.light.color);
    out << "lightCompInt=" << obj.light.intensity << "\n";
    out << "lightCompRange=" << obj.light.range << "\n";
    out << "lightCompSpot=" << obj.light.spotCutoffDeg << "\n";
}

bool ProjectManager::savePrefab(const std::string& prefabName, int rootObjectId, const World& world) {
    if(!validLeaf(prefabName))return false;
    auto ids=world.subtreeIds(rootObjectId);
    if(ids.empty())return false;
    std::error_code ec;
    fs::create_directories(fs::u8path(getPrefabsDir()),ec);
    if(ec)return false;
    auto path=fs::u8path(getPrefabsDir())/fs::u8path(prefabName);
    if(toLowerAscii(path.extension().u8string())!=".fluxprefab")path+=".fluxprefab";
    auto scratch=path;
    scratch+=".writing-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    std::ofstream out(scratch,std::ios::binary);
    if(!out)return false;
    out<<std::setprecision(9);
    for(int id:ids)writeSingleObject(out,*world.findById(id),current.rootDir);
    out.close();
    if(!out || !replaceFile(scratch,path)){
        fs::remove(scratch,ec);return false;
    }
    return true;
}

bool ProjectManager::saveScene(const std::string& sceneName, const World& world, const RenderSettings& s) {
    if(!validLeaf(sceneName))return false;
    std::error_code ec;
    fs::create_directories(fs::u8path(getScenesDir()), ec);
    if(ec)return false;
    const auto path=fs::u8path(getScenesDir())/fs::u8path(sceneName);
    auto scratch=path;
    scratch+=".writing-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    std::ofstream out(scratch,std::ios::binary);
    if (!out.is_open()) return false;
    out.precision(9);

    auto writeVec3 = [&](const char* k, const glm::vec3& v) {
        out << k << "=" << v.x << " " << v.y << " " << v.z << "\n";
    };

    out << "[SETTINGS]\n";
    if (!s.environmentFile.empty()) {
        out << "environment=" << s.environmentFile << "\n";
        out << "editableEnvironment=" << s.editableEnvironment << "\n";
        out << "bakedLighting=" << s.bakedLighting << "\n";
        out << "planarReflections=" << s.planarReflections << "\n";
        out << "bodyLens=" << s.bodyLens << "\n";
        out << "flashlight=" << s.flashlight << "\n";
        out << "shutterMs=" << s.shutterMs << "\n";
    }
    out << "ssaoEnabled=" << s.ssaoEnabled << "\n";
    out << "ssaoRadius=" << s.ssaoRadius << "\n";
    out << "ssaoIntensity=" << s.ssaoIntensity << "\n";
    out << "maxRayDistance=" << s.maxRayDistance << "\n";
    out << "lightNearPlane=" << s.lightNearPlane << "\nlightFarPlane=" << s.lightFarPlane << "\n";
    writeVec3("gravity", world.getGravity());
    writeVec3("lightPos", world.getLightPos());
    writeVec3("lightColor", world.getLightColor());
    out << "lightIntensity=" << world.getLightIntensity() << "\n";
    out << "volumetricEnabled=" << (s.volumetricEnabled ? 1 : 0) << "\n";
    out << "volumetricSteps=" << s.volumetricSteps << "\n";
    out << "scatteringG=" << s.scatteringG << "\n";
    out << "fogDensity=" << s.fogDensity << "\n";
    out << "volumetricIntensity=" << s.volumetricIntensity << "\n";
    out << "fogZoneEnabled=" << (s.fogZoneEnabled ? 1 : 0) << "\n";
    writeVec3("fogZoneCenter", s.fogZoneCenter);
    out << "fogZoneRadius=" << s.fogZoneRadius << "\n";
    out << "fogZoneDensity=" << s.fogZoneDensity << "\n";
    out << "exposure=" << s.exposure << "\n";
    out << "bloomGain=" << s.bloom << "\ncontrast=" << s.contrast << "\nsaturation=" << s.saturation << "\n";
    out << "autoExposure=" << s.autoExposure << "\nadaptation=" << s.adaptation << "\n";
    out << "focusDistance=" << s.focusDistance << "\napertureBlur=" << s.apertureBlur << "\n";
    out << "screenReflections=" << s.screenReflections << "\nreflectionGain=" << s.reflectStrength << "\n";
    out << "sunPower=" << s.sunPower << "\n";
    writeVec3("colorBalance",s.colorBalance);
    writeVec3("sunTint",s.sunTint);
    out << "vignetteStrength=" << s.vignetteStrength << "\n";
    out << "fisheye=" << s.fisheye << "\n";
    out << "chromaticAberration=" << s.chromaticAberration << "\n";
    out << "filmGrain=" << s.filmGrain << "\n";
    out << "starDensity=" << s.starDensity << "\n";
    out << "nebulaIntensity=" << s.nebulaIntensity << "\n";
    writeVec3("spaceBgColor", s.spaceBgColor);
    out << "skyMode=" << s.skyMode << "\n";
    out << "skyboxFolder=" << portableAsset(s.skyboxFolder,current.rootDir) << "\n";
    out << "shadowsEnabled=" << (s.shadowsEnabled ? 1 : 0) << "\n";
    out << "shadowOrthoSize=" << s.shadowOrthoSize << "\n";
    out << "starBrightness=" << s.starBrightness << "\n";
    out << "fxaaEnabled=" << (s.fxaaEnabled ? 1 : 0) << "\n";
    out << "showEditorGrid=" << (s.showEditorGrid ? 1 : 0) << "\n";

    for (const auto& obj : world.getObjects()) {
        writeSingleObject(out,obj,current.rootDir);
    }
    out.close();
    if(!out || !replaceFile(scratch,path)){
        fs::remove(scratch,ec);return false;
    }
    if(sceneName!=current.activeScene){
        auto manifest=current.rootDir+"/project.fluxproj";
        std::ifstream in(fs::u8path(manifest),std::ios::binary);
        std::string line,data;
        while(std::getline(in,line))if(line.rfind("activeScene=",0)!=0)data+=line+"\n";
        if(in.bad() || data.empty())return false;
        in.close();
        if(!saveText(manifest,data+"activeScene="+sceneName+"\n"))return false;
    }
    current.activeScene=sceneName;
    return true;
}

static void parseObjectProperty(SceneObject& curObj, const std::string& k, const std::string& v,
                                const std::function<glm::vec3(const std::string&)>& parseVec3,
                                const std::function<glm::vec4(const std::string&)>& parseVec4,
                                const std::function<std::string(const std::string&)>& decodeNl) {
    if (k == "id") { curObj.id = std::stoi(v); return; }
    if (k == "parentId") { curObj.parentId = std::stoi(v); return; }
    if (k == "name") { curObj.name = v; return; }
    if (k == "active") { curObj.active = (std::stoi(v) != 0); return; }
    if (k == "pos") { curObj.position = parseVec3(v); return; }
    if (k == "rot") { curObj.rotation = parseVec3(v); return; }
    if (k == "scale") { curObj.scale = parseVec3(v); return; }
    if (k == "meshEnabled") { curObj.mesh.enabled = (std::stoi(v) != 0); return; }
    if (k == "shape") { curObj.mesh.shape = static_cast<ObjectShape>(std::stoi(v)); return; }
    if(k=="libraryCollision"){curObj.mesh.libraryCollision=v!="0";return;}
    if (k == "part") { curObj.mesh.part = std::stoi(v); return; }
    if (k == "pbrOverride") { curObj.mesh.materialOverride = v; return; }
    if (k == "modelPath") { curObj.mesh.modelPath = v; return; }
    if (k == "texturePath") { curObj.mesh.texturePath = v; return; }
    if (k == "normalMapPath") { curObj.mesh.normalMapPath = v; return; }
    if (k == "roughnessMapPath") { curObj.mesh.roughnessMapPath = v; return; }
    if (k == "materialGraph") { curObj.mesh.materialGraph = v; return; }
    if (k == "uvTiling") { std::istringstream iss(v); iss >> curObj.mesh.uvTiling.x >> curObj.mesh.uvTiling.y; return; }
    if (k == "albedo") { curObj.mesh.albedo = parseVec3(v); return; }
    if (k == "roughness") { curObj.mesh.roughness = std::stof(v); return; }
    if (k == "metallic") { curObj.mesh.metallic = std::stof(v); return; }
    if (k == "emissionColor") { curObj.mesh.emissionColor = parseVec3(v); return; }
    if (k == "emissionStrength") { curObj.mesh.emissionStrength = std::stof(v); return; }
    if (k == "castsShadow") { curObj.mesh.castsShadow = (std::stoi(v) != 0); return; }
    if (k == "colEnabled") { curObj.collider.enabled = (std::stoi(v) != 0); return; }
    if (k == "colShape") { curObj.collider.shape = static_cast<ColliderShape>(std::stoi(v)); return; }
    if (k == "colSize") { curObj.collider.size = parseVec3(v); return; }
    if (k == "colRadius") { curObj.collider.radius = std::stof(v); return; }
    if (k == "colHeight") { curObj.collider.height = std::stof(v); return; }
    if (k == "colCenter") { curObj.collider.center = parseVec3(v); return; }
    if (k == "colTrigger") { curObj.collider.isTrigger = (std::stoi(v) != 0); return; }
    if (k == "colConvex") { curObj.collider.isConvex = (std::stoi(v) != 0); return; }
    if (k == "rbEnabled") { curObj.rigidbody.enabled = (std::stoi(v) != 0); return; }
    if (k == "freezeX") { curObj.rigidbody.freezeRotationX = (std::stoi(v) != 0); return; }
    if (k == "freezeY") { curObj.rigidbody.freezeRotationY = (std::stoi(v) != 0); return; }
    if (k == "freezeZ") { curObj.rigidbody.freezeRotationZ = (std::stoi(v) != 0); return; }
    if (k == "physEnabled") { curObj.rigidbody.enabled = (std::stoi(v) != 0); curObj.collider.enabled = true; return; }
    if (k == "mass") { curObj.rigidbody.mass = std::stof(v); return; }
    if (k == "friction") { curObj.rigidbody.friction = std::stof(v); return; }
    if (k == "restitution") { curObj.rigidbody.restitution = std::stof(v); return; }
    if (k == "linDamp") { curObj.rigidbody.linearDamping = std::stof(v); return; }
    if (k == "angDamp") { curObj.rigidbody.angularDamping = std::stof(v); return; }
    if(k=="rbGravityScale"){curObj.rigidbody.gravityScale=std::stof(v);return;}
    if(k=="rbCCD"){curObj.rigidbody.continuous=std::stoi(v)!=0;return;}
    if(k=="charHeight"){curObj.character.height=std::stof(v);return;}
    if(k=="charRadius"){curObj.character.radius=std::stof(v);return;}
    if(k=="charSlope"){curObj.character.slopeLimit=std::stof(v);return;}
    if(k=="charStep"){curObj.character.stepHeight=std::stof(v);return;}
    if(k=="charGrace"){curObj.character.groundGrace=std::stof(v);return;}
    if(k=="charBuffer"){curObj.character.jumpBuffer=std::stof(v);return;}
    if (k == "kinematic") { curObj.rigidbody.isKinematic = (std::stoi(v) != 0); return; }
    if (k == "audEnabled") { curObj.audio.enabled = (std::stoi(v) != 0); return; }
    if (k == "audClip") { curObj.audio.clipPath = v; return; }
    if (k == "audVol") { curObj.audio.volume = std::stof(v); return; }
    if (k == "audPitch") { curObj.audio.pitch = std::stof(v); return; }
    if (k == "audLoop") { curObj.audio.loop = (std::stoi(v) != 0); return; }
    if (k == "aud3D") { curObj.audio.is3D = (std::stoi(v) != 0); return; }
    if (k == "partEnabled") { curObj.particles.enabled = (std::stoi(v) != 0); return; }
    if (k == "partRate") { curObj.particles.emissionRate = std::stof(v); return; }
    if (k == "partLife") { curObj.particles.lifetime = std::stof(v); return; }
    if (k == "partStartCol") { curObj.particles.startColor = parseVec3(v); return; }
    if (k == "partEndCol") { curObj.particles.endColor = parseVec3(v); return; }
    if (k == "partStartSz") { curObj.particles.startSize = std::stof(v); return; }
    if (k == "partEndSz") { curObj.particles.endSize = std::stof(v); return; }
    if (k == "partTex") { curObj.particles.texturePath = v; return; }
    if (k == "scriptEnabled") { curObj.script.enabled = (std::stoi(v) != 0); return; }
    if (k == "scriptPath") { curObj.script.scriptPath = v; return; }
    if (k == "camEnabled") { curObj.camera.enabled = (std::stoi(v) != 0); return; }
    if (k == "camMain") { curObj.camera.isMainCamera = (std::stoi(v) != 0); return; }
    if (k == "camOrtho") { curObj.camera.orthographic = (std::stoi(v) != 0); return; }
    if (k == "camOrthoSz") { curObj.camera.orthoSize = std::stof(v); return; }
    if (k == "camFov") { curObj.camera.fov = std::stof(v); return; }
    if (k == "camNear") { curObj.camera.nearPlane = std::stof(v); return; }
    if (k == "camFar") { curObj.camera.farPlane = std::stof(v); return; }
    if (k == "camSens") { curObj.camera.mouseSensitivity = std::stof(v); return; }
    if (k == "camRoll") { curObj.camera.roll = std::stof(v); return; }
    if (k == "camSmooth") { curObj.camera.smoothFollow = std::stof(v); return; }
    if (k == "camShake") { curObj.camera.shakeIntensity = std::stof(v); return; }
    if (k == "camShakeDecay") { curObj.camera.shakeDecay = std::stof(v); return; }
    if (k == "camPreviewFx") { curObj.camera.previewInEditor = (std::stoi(v) != 0); return; }
    if (k == "camEffect") {
        std::istringstream iss(v);
        int t = 0, en = 1;
        CameraEffect fx;
        if (iss >> t >> en >> fx.intensity >> fx.param1 >> fx.param2 >> fx.color.r >> fx.color.g >> fx.color.b) {
            fx.type = static_cast<CameraEffectType>(t);
            fx.enabled = (en != 0);
            curObj.camera.effects.push_back(fx);
        }
        return;
    }
    if (k == "charEnabled") { curObj.character.enabled = (std::stoi(v) != 0); return; }
    if (k == "charSpeed") { curObj.character.moveSpeed = std::stof(v); return; }
    if (k == "charJump") { curObj.character.jumpForce = std::stof(v); return; }
    if (k == "charGrav") { curObj.character.gravity = std::stof(v); return; }
    if (k == "charCanGrab") { curObj.character.canGrab = (std::stoi(v) != 0); return; }
    if (k == "charGrabRange") { curObj.character.grabRange = std::stof(v); return; }
    if (k == "charGrabDist") { curObj.character.grabDistance = std::stof(v); return; }
    if (k == "charThrowForce") { curObj.character.throwForce = std::stof(v); return; }
    if (k == "charTools") { curObj.character.physicsToolsEnabled = (std::stoi(v) != 0); return; }
    if (k == "sbEnabled") { curObj.softbody.enabled = (std::stoi(v) != 0); return; }
    if (k == "sbShape") { curObj.softbody.shape = static_cast<SoftBodyShape>(std::stoi(v)); return; }
    if (k == "sbRes") { curObj.softbody.resolution = std::stoi(v); return; }
    if (k == "sbMass") { curObj.softbody.mass = std::stof(v); return; }
    if (k == "sbStiff") { curObj.softbody.stiffness = std::stof(v); return; }
    if (k == "sbPose") { curObj.softbody.poseMatch = std::stof(v); return; }
    if (k == "sbVol") { curObj.softbody.volumePreserve = std::stof(v); return; }
    if (k == "sbPress") { curObj.softbody.pressure = std::stof(v); return; }
    if (k == "sbDamp") { curObj.softbody.damping = std::stof(v); return; }
    if (k == "sbFric") { curObj.softbody.friction = std::stof(v); return; }
    if (k == "sbOpac") { curObj.softbody.opacity = std::stof(v); return; }
    if (k == "sbSss") { curObj.softbody.sssStrength = std::stof(v); return; }
    if (k == "sbPin") { curObj.softbody.pinMode = std::stoi(v); return; }
    if (k == "sbSelf") { curObj.softbody.selfCollision = (std::stoi(v) != 0); return; }
    if (k == "ffEnabled") { curObj.forceField.enabled = (std::stoi(v) != 0); return; }
    if (k == "ffType") { curObj.forceField.type = static_cast<ForceFieldType>(std::stoi(v)); return; }
    if (k == "ffStr") { curObj.forceField.strength = std::stof(v); return; }
    if (k == "ffRad") { curObj.forceField.radius = std::stof(v); return; }
    if (k == "ffDir") { curObj.forceField.direction = parseVec3(v); return; }
    if (k == "ffSoft") { curObj.forceField.affectSoftBodies = (std::stoi(v) != 0); return; }
    if (k == "ffRigid") { curObj.forceField.affectRigidBodies = (std::stoi(v) != 0); return; }
    if (k == "ffChar") { curObj.forceField.affectCharacter = (std::stoi(v) != 0); return; }
    if (k == "jointEnabled") { curObj.joint.enabled = (std::stoi(v) != 0); return; }
    if (k == "jointType") { curObj.joint.type = static_cast<JointType>(std::stoi(v)); return; }
    if (k == "jointTarget") { curObj.joint.connectedObjectId = std::stoi(v); return; }
    if (k == "jointAnchor") { curObj.joint.anchor = parseVec3(v); return; }
    if (k == "jointConnAnchor") { curObj.joint.connectedAnchor = parseVec3(v); return; }
    if (k == "jointAxis") { curObj.joint.axis = parseVec3(v); return; }
    if (k == "jointLimits") { std::istringstream iss(v); iss >> curObj.joint.limitLow >> curObj.joint.limitHigh >> curObj.joint.twistLimit; return; }
    if (k == "jointDisableCol") { curObj.joint.disableCollision = (std::stoi(v) != 0); return; }
    if (k == "uiEnabled") { curObj.ui.enabled = (std::stoi(v) != 0); return; }
    if (k == "uiType") { curObj.ui.type = static_cast<UIElementType>(std::stoi(v)); return; }
    if (k == "uiAnchor") { curObj.ui.anchor = static_cast<UIAnchor>(std::stoi(v)); return; }
    if (k == "uiAlign") { curObj.ui.textAlign = static_cast<UITextAlign>(std::stoi(v)); return; }
    if (k == "uiPos") { std::istringstream iss(v); iss >> curObj.ui.pos.x >> curObj.ui.pos.y; return; }
    if (k == "uiSize") { std::istringstream iss(v); iss >> curObj.ui.size.x >> curObj.ui.size.y; return; }
    if (k == "uiVis") { curObj.ui.visible = (std::stoi(v) != 0); return; }
    if (k == "uiText") { curObj.ui.text = decodeNl(v); return; }
    if (k == "uiTex") { curObj.ui.texturePath = v; return; }
    if (k == "uiFontSz") { curObj.ui.fontSize = std::stof(v); return; }
    if (k == "uiBgCol") { curObj.ui.bgColor = parseVec4(v); return; }
    if (k == "uiTxtCol") { curObj.ui.textColor = parseVec4(v); return; }
    if (k == "uiFillCol") { curObj.ui.fillColor = parseVec4(v); return; }
    if (k == "uiBdrCol") { curObj.ui.borderColor = parseVec4(v); return; }
    if (k == "uiBdrW") { curObj.ui.borderWidth = std::stof(v); return; }
    if (k == "uiRadius") { curObj.ui.cornerRadius = std::stof(v); return; }
    if (k == "uiVal") { curObj.ui.value = std::stof(v); return; }
    if (k == "uiZ") { curObj.ui.zOrder = std::stoi(v); return; }
    if (k == "lightEnabled") { curObj.light.enabled = (std::stoi(v) != 0); return; }
    if (k == "lightType") { curObj.light.type = static_cast<LightType>(std::stoi(v)); return; }
    if (k == "lightCompCol") { curObj.light.color = parseVec3(v); return; }
    if (k == "lightCompInt") { curObj.light.intensity = std::stof(v); return; }
    if (k == "lightCompRange") { curObj.light.range = std::stof(v); return; }
    if (k == "lightCompSpot") { curObj.light.spotCutoffDeg = std::stof(v); return; }
}

SceneObject* ProjectManager::instantiatePrefab(const std::string& prefabPath, World& world, const glm::vec3& spawnPos) {
    std::ifstream in(fs::u8path(prefabPath), std::ios::binary);
    if (!in.is_open()) return nullptr;

    std::vector<SceneObject> loaded;
    SceneObject curObj;
    bool inObj = false;

    auto parseVec3 = [](const std::string& v) {
        glm::vec3 res(0.0f);
        std::istringstream iss(v);
        iss >> res.x >> res.y >> res.z;
        return res;
    };
    auto parseVec4 = [](const std::string& v) {
        glm::vec4 res(1.0f);
        std::istringstream iss(v);
        iss >> res.x >> res.y >> res.z >> res.w;
        return res;
    };
    auto decodeNl = [](const std::string& s) {
        std::string outStr;
        outStr.reserve(s.size());
        for (size_t i = 0; i < s.size(); ++i) {
            if (s[i] == '\\' && i + 1 < s.size() && s[i + 1] == 'n') {
                outStr += '\n';
                ++i;
            } else {
                outStr += s[i];
            }
        }
        return outStr;
    };

    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        if (line == "[OBJECT]") {
            if (inObj) loaded.push_back(curObj);
            curObj = SceneObject();
            inObj = true;
            continue;
        }
        if (!inObj) continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);
        std::string v = line.substr(eq + 1);
        try{parseObjectProperty(curObj,k,v,parseVec3,parseVec4,decodeNl);}
        catch(const std::exception&){return nullptr;}
    }
    if(inObj)loaded.push_back(std::move(curObj));
    if(loaded.empty() || in.bad())return nullptr;
    for(auto& obj:loaded)resolveObject(obj,current.rootDir);
    loaded.front().position=spawnPos;
    return world.insertSubtree(std::move(loaded),0,false);
}

bool ProjectManager::readScene(const std::string& sceneName,WorldSnapshot& data,RenderSettings& s)const {
    if(!validLeaf(sceneName))return false;
    std::string path = getScenesDir() + "/" + sceneName;
    std::ifstream in(fs::u8path(path), std::ios::binary);
    if (!in.is_open()) return false;

    s.assetRoot = current.rootDir + "/Assets";

    enum Section { NONE, SETTINGS, OBJECT } sec = NONE;
    SceneObject curObj;

    auto parseVec3 = [](const std::string& v) {
        glm::vec3 res(0.0f);
        std::istringstream iss(v);
        iss >> res.x >> res.y >> res.z;
        return res;
    };

    auto parseVec4 = [](const std::string& v) {
        glm::vec4 res(1.0f);
        std::istringstream iss(v);
        iss >> res.x >> res.y >> res.z >> res.w;
        return res;
    };

    auto decodeNl = [](const std::string& s) {
        std::string outStr;
        outStr.reserve(s.size());
        for (size_t i = 0; i < s.size(); ++i) {
            if (s[i] == '\\' && i + 1 < s.size() && s[i + 1] == 'n') {
                outStr += '\n';
                ++i;
            } else {
                outStr += s[i];
            }
        }
        return outStr;
    };

    std::string line;
    try {
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        if (line == "[SETTINGS]") { if(sec!=NONE)return false;sec = SETTINGS; continue; }
        if (line == "[OBJECT]") {
            if (sec == OBJECT) data.objects.push_back(std::move(curObj));
            curObj = SceneObject();
            sec = OBJECT;
            continue;
        }
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);
        std::string v = line.substr(eq + 1);

        if (sec == SETTINGS) {
            if (k == "environment") s.environmentFile = v;
            else if (k == "editableEnvironment") s.editableEnvironment = (v == "1");
            else if (k == "bakedLighting") s.bakedLighting = (v == "1");
            else if (k == "planarReflections") s.planarReflections = (v == "1");
            else if (k == "bodyLens") s.bodyLens = (v == "1");
            else if (k == "flashlight") s.flashlight = (v == "1");
            else if (k == "shutterMs") s.shutterMs = std::stof(v);
            else if (k == "ssaoEnabled") s.ssaoEnabled = (v == "1");
            else if (k == "ssaoRadius") s.ssaoRadius = std::stof(v);
            else if (k == "ssaoIntensity") s.ssaoIntensity = std::stof(v);
            else if (k == "gravity") data.gravity=parseVec3(v);
            else if (k == "lightPos") data.lightPos=parseVec3(v);
            else if (k == "lightColor") data.lightColor=parseVec3(v);
            else if (k == "lightIntensity") data.lightIntensity=std::stof(v);
            else if (k == "maxRayDistance") s.maxRayDistance=std::stof(v);
            else if (k == "lightNearPlane") s.lightNearPlane=std::stof(v);
            else if (k == "lightFarPlane") s.lightFarPlane=std::stof(v);
            else if (k == "volumetricEnabled") s.volumetricEnabled = (std::stoi(v) != 0);
            else if (k == "volumetricSteps") s.volumetricSteps = std::stoi(v);
            else if (k == "scatteringG") s.scatteringG = std::stof(v);
            else if (k == "fogDensity") s.fogDensity = std::stof(v);
            else if (k == "volumetricIntensity") s.volumetricIntensity = std::stof(v);
            else if (k == "fogZoneEnabled") s.fogZoneEnabled = (std::stoi(v) != 0);
            else if (k == "fogZoneCenter") s.fogZoneCenter = parseVec3(v);
            else if (k == "fogZoneRadius") s.fogZoneRadius = std::stof(v);
            else if (k == "fogZoneDensity") s.fogZoneDensity = std::stof(v);
            else if (k == "exposure") s.exposure = std::stof(v);
            else if (k == "bloomGain") s.bloom = std::clamp(std::stof(v),0.f,6.f);
            else if (k == "contrast") s.contrast = std::clamp(std::stof(v),.2f,2.f);
            else if (k == "saturation") s.saturation = std::clamp(std::stof(v),0.f,2.f);
            else if (k == "autoExposure") s.autoExposure = (v=="1");
            else if (k == "adaptation") s.adaptation = std::clamp(std::stof(v),.05f,5.f);
            else if (k == "focusDistance") s.focusDistance = std::clamp(std::stof(v),.05f,250.f);
            else if (k == "apertureBlur") s.apertureBlur = std::clamp(std::stof(v),0.f,16.f);
            else if (k == "screenReflections") s.screenReflections = (v=="1");
            else if (k == "reflectionGain") s.reflectStrength = std::clamp(std::stof(v),0.f,1.f);
            else if (k == "sunPower") s.sunPower = std::clamp(std::stof(v),0.f,6.f);
            else if (k == "sunTint") s.sunTint = parseVec3(v);
            else if (k == "colorBalance") s.colorBalance = parseVec3(v);
            else if (k == "vignetteStrength") s.vignetteStrength = std::stof(v);
            else if (k == "fisheye") s.fisheye = std::stof(v);
            else if (k == "chromaticAberration") s.chromaticAberration = std::stof(v);
            else if (k == "filmGrain") s.filmGrain = std::stof(v);
            else if (k == "starDensity") s.starDensity = std::stof(v);
            else if (k == "nebulaIntensity") s.nebulaIntensity = std::stof(v);
            else if (k == "spaceBgColor") s.spaceBgColor = parseVec3(v);
            else if (k == "skyMode") s.skyMode = std::stoi(v);
            else if (k == "skyboxFolder") s.skyboxFolder = v;
            else if (k == "shadowsEnabled") s.shadowsEnabled = (std::stoi(v) != 0);
            else if (k == "shadowOrthoSize") s.shadowOrthoSize = std::stof(v);
            else if (k == "starBrightness") s.starBrightness = std::stof(v);
            else if (k == "fxaaEnabled") s.fxaaEnabled = (std::stoi(v) != 0);
            else if (k == "showEditorGrid") s.showEditorGrid = (std::stoi(v) != 0);
        } else if (sec == OBJECT) {
            parseObjectProperty(curObj, k, v, parseVec3, parseVec4, decodeNl);
        }
    }
    }catch(const std::exception&){return false;}
    if(sec==NONE || in.bad())return false;
    if(sec==OBJECT)data.objects.push_back(std::move(curObj));
    resolveAsset(s.skyboxFolder,current.rootDir);
    std::unordered_map<int,int> parents;
    for(auto& o:data.objects){
        resolveObject(o,current.rootDir);
        if(o.id<=0 || !parents.emplace(o.id,o.parentId).second)return false;
        if(!std::isfinite(glm::length(o.position)+glm::length(o.scale)+glm::length(o.rotation)))return false;
    }
    for(auto& o:data.objects){
        int next=o.parentId;
        for(size_t depth=0;next!=0;++depth){
            auto parent=parents.find(next);
            if(parent==parents.end() || next==o.id || depth>data.objects.size())return false;
            next=parent->second;
        }
    }
    return true;
}

bool ProjectManager::loadScene(const std::string& sceneName, World& world, RenderSettings& settings) {
    WorldSnapshot data;
    RenderSettings s{};
    if(!readScene(sceneName,data,s))return false;
    current.activeScene=sceneName;
    settings=std::move(s);
    world.restoreSnapshot(data);
    return true;
}

BuildSettings ProjectManager::loadBuildSettings()const {
    BuildSettings cfg;
    std::ifstream in(fs::u8path(current.rootDir)/"Settings"/"build.fluxcfg",std::ios::binary);
    if(!(in>>std::quoted(cfg.gameTitle)>>std::quoted(cfg.version)>>std::quoted(cfg.author)
         >>std::quoted(cfg.startupScene)>>std::quoted(cfg.iconPath)
         >>cfg.width>>cfg.height>>cfg.fullscreen>>cfg.makeZip) ||
       !validLeaf(cfg.gameTitle) || cfg.width<320 || cfg.height<240 || cfg.width>8192 || cfg.height>8192){
        cfg=BuildSettings{};
        cfg.gameTitle=current.name;
        cfg.startupScene=current.activeScene;
    }
    if(!validLeaf(cfg.startupScene) || !fs::is_regular_file(fs::u8path(getScenesDir())/fs::u8path(cfg.startupScene)))
        cfg.startupScene=current.activeScene;
    return cfg;
}

bool ProjectManager::saveBuildSettings(const BuildSettings& cfg)const {
    std::ostringstream data;
    data<<std::quoted(cfg.gameTitle)<<'\n'<<std::quoted(cfg.version)<<'\n'<<std::quoted(cfg.author)<<'\n'
        <<std::quoted(cfg.startupScene)<<'\n'<<std::quoted(cfg.iconPath)<<'\n'
        <<cfg.width<<' '<<cfg.height<<' '<<cfg.fullscreen<<' '<<cfg.makeZip<<'\n';
    return saveText(current.rootDir+"/Settings/build.fluxcfg",data.str());
}

#ifdef _WIN32
static bool archiveGame(const fs::path& folder,const fs::path& scratch){
    wchar_t system[MAX_PATH]{};
    auto length=GetSystemDirectoryW(system,MAX_PATH);
    if(!length || length>=MAX_PATH)return false;
    auto tool=fs::path(system)/L"tar.exe";
    auto work=fs::absolute(folder.parent_path());
    const auto temp=work/scratch.filename();
    // Windows tar defaults to the current ANSI code page for ZIP filenames.
    std::wstring cmd=L"tar.exe -a -cf \""+temp.filename().wstring()+
        L"\" --options zip:hdrcharset=UTF-8 -- \""+folder.filename().wstring()+L"\"";
    STARTUPINFOW startup{};
    startup.cb=sizeof(startup);
    PROCESS_INFORMATION process{};
    if(!CreateProcessW(tool.c_str(),cmd.data(),nullptr,nullptr,FALSE,CREATE_NO_WINDOW,nullptr,
                       work.c_str(),&startup,&process))return false;
    CloseHandle(process.hThread);
    WaitForSingleObject(process.hProcess,INFINITE);
    DWORD code=1;
    GetExitCodeProcess(process.hProcess,&code);
    CloseHandle(process.hProcess);
    std::error_code ec;
    if(!code){
        auto archive=folder;
        archive+=".zip";
        fs::rename(temp,archive,ec);
        if(!ec)return true;
    }
    fs::remove(temp,ec);
    return false;
}
#endif

bool ProjectManager::buildProject(const World& world, const RenderSettings& settings, const BuildSettings& buildCfg,
                                  std::string& outBuildExePath, std::string& outLog) {
    if(!saveScene(current.activeScene,world,settings)){
        outLog="Could not save the scene. The previous build is unchanged";return false;
    }
    return publish(buildCfg,outBuildExePath,outLog);
}

// Runs on a worker with a private copy of ProjectInfo. No live world or graphics
// objects are touched. Publish via a sibling directory so failed copies cannot
// silently leave old shaders next to a new executable.
bool ProjectManager::publish(const BuildSettings& buildCfg,std::string& outBuildExePath,std::string& outLog,
                             const std::function<void(float)>& progress)const try {
    auto safeName=buildCfg.gameTitle.empty()?current.name:buildCfg.gameTitle;
    const auto sceneToBoot=buildCfg.startupScene.empty()?current.activeScene:buildCfg.startupScene;
    if(!validLeaf(safeName) || !validLeaf(sceneToBoot)){
        outLog="Use a game title and a scene name without path separators";return false;
    }
    if(buildCfg.version.find_first_of("\r\n")!=std::string::npos ||
       buildCfg.author.find_first_of("\r\n")!=std::string::npos){
        outLog="Version and author must be single lines";return false;
    }
    auto root=fs::u8path(current.rootDir);
    auto dir=fs::u8path(getBuildsDir());
    if(!fs::is_regular_file(root/"Assets"/"Scenes"/fs::u8path(sceneToBoot))){
        outLog="The startup scene is missing";return false;
    }
    WorldSnapshot startup;
    RenderSettings sceneSettings;
    if(!readScene(sceneToBoot,startup,sceneSettings)){
        outLog="Cannot read "+sceneToBoot+". Open and repair the startup scene before building";
        return false;
    }
    LuaEngine checker;
    if(!checker.initialize(nullptr,nullptr)){outLog="Cannot initialize the Lua compiler";return false;}
    std::string script;
    int line=0;
    if(!checker.checkComponents(startup.objects,getScriptsDir(),outLog,script,line))return false;
    fs::create_directories(dir);
    auto target=dir/fs::u8path(safeName);
    for(int n=2;fs::exists(target) || fs::exists(fs::u8path(target.u8string()+".zip"));++n)
        target=dir/fs::u8path(safeName+" ("+std::to_string(n)+")");
    auto staging=dir/fs::u8path(".publishing-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    auto relative=fs::path("Projects")/root.filename();
    struct File {fs::path from,to;uintmax_t size;};
    std::vector<File> files;
    uintmax_t bytes=0;
    auto add=[&](fs::path from,fs::path to){
        if(!fs::is_regular_file(from))throw std::runtime_error("Missing runtime file "+from.u8string());
        auto size=fs::file_size(from);
        files.push_back({from,to,size});bytes+=size;
    };
    fs::path tools=".";
#ifdef _WIN32
    wchar_t host[32768]{};
    if(GetModuleFileNameW(nullptr,host,32768)){
        auto folder=fs::path(host).parent_path();
        if(fs::is_regular_file(folder/"FluxPlayer.exe"))tools=folder;
    }
#endif
    add(tools/"FluxPlayer.exe",fs::u8path(safeName+".exe"));
    add(tools/"assimp-vc143-mt.dll","assimp-vc143-mt.dll");
#ifdef _MSC_VER
    for(auto name:{"msvcp140.dll","vcruntime140.dll","vcruntime140_1.dll"})add(tools/name,name);
#endif
    auto tree=[&](const fs::path& src,const fs::path& dest){
        // Asset trees can contain a junction to a shared texture library. Walk
        // it once per logical path, with an ancestor check to detect loops.
        std::vector<fs::path> chain;
        std::function<void(const fs::path&)> visit=[&](const fs::path& rel){
            auto folder=src/rel;
            auto real=fs::canonical(folder);
            if(chain.size()>96 || std::find(chain.begin(),chain.end(),real)!=chain.end() ||
               fs::equivalent(real,dir))throw std::runtime_error("Cyclic asset folder "+rel.u8string());
            chain.push_back(real);
            for(const auto& file:fs::directory_iterator(folder)){
                auto leaf=file.path().filename();
                if(file.is_directory()){visit(rel/leaf);continue;}
                if(leaf.u8string().find(".writing-")!=std::string::npos)continue;
                add(file.path(),dest/rel/leaf);
            }
            chain.pop_back();
        };
        visit({});
    };
    tree("shaders","shaders");
    if(fs::is_directory("sounds"))tree("sounds","sounds");
    auto assets=fs::absolute(root/"Assets").lexically_normal();
    std::unordered_set<std::string> seen;
    auto check=[&](const std::string& value,const std::string& object){
        if(value.empty() || !seen.insert(value).second)return;
        auto file=fs::u8path(value).lexically_normal();
        if(!fs::is_regular_file(file))throw std::runtime_error(object+": missing "+value);
        auto rel=fs::absolute(file).lexically_normal().lexically_relative(assets);
        if(!rel.empty() && *rel.begin()!="..")return;
        if(*file.begin()=="sounds")return;
        if(*file.begin()=="textures"){
            add(file,file);
            return;
        }
        throw std::runtime_error(object+": import "+value+" into Assets before building");
    };
    if(!sceneSettings.environmentFile.empty()){
        auto env=assets/fs::u8path(sceneSettings.environmentFile);
        check(env.u8string(),sceneToBoot);
        if(sceneSettings.editableEnvironment)check(env.replace_extension(".fparts").u8string(),sceneToBoot);
        for(auto name:{"day.hdr","signs.png"})check((env.parent_path()/name).u8string(),sceneToBoot);
        if(fs::exists(env.parent_path()/"Range.frig"))check((env.parent_path()/"Armory.frig").u8string(),sceneToBoot);
    }
    if(sceneSettings.skyMode==1 && sceneSettings.skyboxFolder=="textures/skybox")
        tree("textures/skybox","textures/skybox");
    std::unordered_set<std::string> models;
    for(const auto& item:startup.objects){
        const auto& mesh=item.mesh;
        if(mesh.enabled && mesh.shape==ObjectShape::CustomModel){
            if(mesh.modelPath.empty())throw std::runtime_error(item.name+": choose a model");
            check(mesh.modelPath,item.name);
            if(models.insert(mesh.modelPath).second)RenderSystem::modelFiles(mesh.modelPath);
        }
        if(mesh.enabled && !mesh.materialGraph.empty())
            check((assets/"Materials"/fs::u8path(mesh.materialGraph)).u8string(),item.name);
        if(mesh.enabled)for(auto* path:{&mesh.texturePath,&mesh.normalMapPath,&mesh.roughnessMapPath})
            check(*path,item.name);
        if(item.audio.enabled)check(item.audio.clipPath,item.name);
        if(item.ui.enabled)check(item.ui.texturePath,item.name);
        if(item.particles.enabled)check(item.particles.texturePath,item.name);
    }
    add(root/"project.fluxproj",relative/"project.fluxproj");
    tree(root/"Assets",relative/"Assets");
    if(fs::is_directory(root/"Settings"))for(auto& file:fs::directory_iterator(root/"Settings")){
        if(file.is_regular_file() && file.path().extension()==".views")
            add(file.path(),relative/"Settings"/file.path().filename());
    }
    if(fs::exists("THIRD_PARTY.txt"))add("THIRD_PARTY.txt","THIRD_PARTY.txt");
    if(!fs::create_directory(staging))throw std::runtime_error("Could not create build staging folder");
    struct Staging {
        fs::path folder;
        bool published=false;
        ~Staging(){if(!published){std::error_code err;fs::remove_all(folder,err);}}
    } temp{staging};
    uintmax_t copied=0;
    for(const auto& file:files){
        auto dest=staging/file.to;
        fs::create_directories(dest.parent_path());
        fs::copy_file(file.from,dest);
        if(fs::file_size(dest)!=file.size)throw std::runtime_error("File changed during build: "+file.to.u8string());
        copied+=file.size;
        if(progress)progress((buildCfg.makeZip?.6f:.98f)*float(double(copied)/std::max(1.,double(bytes))));
    }
    std::error_code ec;
    auto buildDir=staging.u8string();
    auto gameName=fs::u8path(safeName+".exe");
    std::string intermediate=(staging/gameName).u8string();
    std::string iconCfgValue;
    std::string iconSrc = buildCfg.iconPath;
    if (iconSrc.empty() && fs::exists(fs::u8path("textures/icon.ico"))) {
        iconSrc = "textures/icon.ico";
    }
    std::string iconWarn;
    if (!iconSrc.empty() && fs::exists(fs::u8path(iconSrc))) {
        std::string ext = toLowerAscii(fs::u8path(iconSrc).extension().u8string());
        if (ext.empty()) ext = ".png";
        std::string iconDestName = "icon" + ext;
        fs::copy_file(fs::u8path(iconSrc), fs::u8path(buildDir + "/" + iconDestName), fs::copy_options::overwrite_existing, ec);
        if (!ec) {
            iconCfgValue = iconDestName;
#ifdef _WIN32
            if (ext == ".ico") {
                std::string icoErr;
                if (!embedIcoIntoExe(intermediate, iconSrc, icoErr)) {
                    iconWarn = " (EXE icon note: " + icoErr + ")";
                }
            }
#endif
        }
    }

    std::ofstream cfg(fs::u8path(buildDir + "/startup.fluxcfg"), std::ios::binary);
    cfg << "root=" << relative.generic_u8string() << "\n";
    cfg << "projectName=" << safeName << "\n";
    cfg << "version=" << buildCfg.version << "\n";
    cfg << "author=" << buildCfg.author << "\n";
    cfg << "scene=" << sceneToBoot << "\n";
    cfg << "width=" << buildCfg.width << "\n";
    cfg << "height=" << buildCfg.height << "\n";
    cfg << "fullscreen=" << (buildCfg.fullscreen ? 1 : 0) << "\n";
    cfg << "icon=" << iconCfgValue << "\n";
    cfg << "standalone=1\n";

    cfg.close();
    if(!cfg)throw std::runtime_error("Could not write startup settings");
    fs::rename(staging,target);
    temp.published=true;
    outBuildExePath=(target/gameName).u8string();
    outLog="Built "+outBuildExePath+" ("+std::to_string(files.size()+1)+" files)"+iconWarn;
    if(buildCfg.makeZip){
        if(progress)progress(.65f);
#ifdef _WIN32
        if(archiveGame(target,fs::u8path(staging.filename().u8string()+".zip"))){
            outLog="ZIP ready: "+target.u8string()+".zip"+iconWarn;
        }else
#endif
        {
            outLog+=". Could not create ZIP. Share the complete game folder or check Windows tar.exe and free space";
            return false;
        }
    }
    if(progress)progress(1.f);
    return true;
}catch(const std::exception& e){
    outBuildExePath.clear();outLog=e.what();return false;
}

} // namespace Flux
