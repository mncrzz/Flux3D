#include "renderer/FrameMetrics.h"
#include "renderer/CameraEffects.h"
#include "renderer/EnvironmentRenderer.h"
#include "core/AssetQueue.h"
#include "renderer/RenderSystem.h"
#include "scene/World.h"
#include "camera.h"
#include "stb_image.h"
#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace fs = std::filesystem;
namespace Flux {
using namespace Environment;
using glm::mat4;
using glm::vec4;
using std::string;

namespace {
constexpr GLenum Bc7 = 0x8E8C, Bc7Srgb = 0x8E8D;
constexpr GLenum MaxAnisotropy = 0x84FE, MaxAnisotropyLimit = 0x84FF;
constexpr int SunSize = 6144, ProbeSize = 384;
constexpr int MainPass = 0, MirrorPass = 1, ProbePass = 2;

// Reflection captures for the hall, three lower rooms, loft and service yard.
// Each draw group uses a single cube sampler, including on GL 3.3 hardware.
struct Room {
    vec3 center, lower, upper;
};
constexpr Room rooms[] = {{{0, 2.4f, 1}, {-6.48f, 0, -15}, {6.48f, 9.3f, 15}},
                          {{9.14f, 1.54f, -.5f}, {6.61f, 0, -6.762f}, {12, 3.35f, 4.841f}},
                          {{9.238f, 1.7f, -8.93f}, {6.61f, 0, -15}, {12, 3.35f, -6.762f}},
                          {{9.07f, 1.63f, 9.36f}, {6.61f, 0, 4.841f}, {12, 3.35f, 15}},
                          {{9.36f, 5.16f, .67f}, {6.61f, 3.56f, -15}, {12, 6.53f, 15}},
                          {{-.245f, 1.84f, -21}, {-16.51f, -.08f, -31.5f}, {14.51f, 17, -15}}};
int probeAt(vec3 center) {
    if (center.z < -15.f) return 5;
    if (center.x < 6.57f) return 0;
    if (center.y >= 3.545f) return 4;
    if (center.z < -6.762f) return 2;
    return center.z > 4.841f ? 3 : 1;
}

bool extension(const char* name) {
    GLint n = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (int i = 0; i < n; ++i)
        if (!std::strcmp(reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, i)), name)) return true;
    return false;
}

// Read entire mip levels and geometry spans at once. A 4 KiB filebuf on a
// cold drive otherwise produces hundreds of thousands of small reads.
class AssetStream {
    std::unique_ptr<std::FILE, decltype(&std::fclose)> file{nullptr, &std::fclose};
  public:
    explicit AssetStream(const fs::path& path) {
#ifdef _WIN32
        file.reset(_wfopen(path.c_str(), L"rbS"));
#else
        file.reset(std::fopen(path.c_str(), "rb"));
#endif
        if(file) std::setvbuf(file.get(), nullptr, _IONBF, 0);
    }
    bool read(void* data, size_t bytes) {
        return file && std::fread(data, 1, bytes, file.get()) == bytes;
    }
    bool skip(int bytes) { return file && std::fseek(file.get(),bytes,SEEK_CUR)==0; }
};

template <class T> void readArray(AssetStream& in, std::vector<T>& data, size_t count) {
    data.resize(count);
    if (count && !in.read(reinterpret_cast<char*>(data.data()), count * sizeof(T)))
        throw std::runtime_error("Truncated static environment");
}

void bind2D(int slot, GLuint name) {
    glActiveTexture(GL_TEXTURE0 + slot);
    glBindTexture(GL_TEXTURE_2D, name);
}

void filter2D(bool mip = false, bool tile = false) {
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mip ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, tile ? GL_REPEAT : GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, tile ? GL_REPEAT : GL_CLAMP_TO_EDGE);
}

GLuint texture(int w, int h, GLenum fmt, GLenum dataFmt, GLenum type, const void* data = nullptr) {
    GLuint name = 0;
    glGenTextures(1, &name);
    glBindTexture(GL_TEXTURE_2D, name);
    glTexImage2D(GL_TEXTURE_2D, 0, fmt, w, h, 0, dataFmt, type, data);
    filter2D();
    return name;
}

void checkTarget() {
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        throw std::runtime_error("Incomplete environment framebuffer");
}

struct MipChain {
    std::unique_ptr<char[]> data;
    int width=0,original=0,levels=0;
    bool srgb=false;
};
MipChain decodeDDS(const fs::path& path,int limit){
    // The cooker emits square 2D DX10 BC7 textures, mip zero through 1x1.
    AssetStream in(path);
    U32 h[37]{};
    if (!in.read(reinterpret_cast<char*>(h), sizeof(h)) || std::memcmp(h, "DDS ", 4) || h[1] != 124 ||
        h[3] != h[4] || !h[4] || h[4] > 16384 || (h[4] & (h[4] - 1)) || h[7] < 1 || h[7] > 15 ||
        std::memcmp(&h[21], "DX10", 4) || (h[32] != 98 && h[32] != 99) || h[33] != 3 || h[35] != 1)
        throw std::runtime_error("Missing or unsupported BC7 DDS: " + path.u8string());
    MipChain chain;
    chain.original=chain.width=int(h[4]);
    chain.levels=int(h[7]);chain.srgb=h[32]==99;
    size_t bytes=0;
    int skip=0;
    while(chain.width>limit && chain.levels>1){
        skip+=chain.width*chain.width;
        chain.width/=2;--chain.levels;
    }
    for(int i=0;i<chain.levels;i++){
        size_t edge=std::max(4,chain.width>>i);
        bytes+=edge*edge;
    }
    chain.data.reset(new char[bytes]);
    if((skip && !in.skip(skip)) || !in.read(chain.data.get(),bytes))
        throw std::runtime_error("Truncated DDS: "+path.u8string());
    return chain;
}
GLuint uploadDDS(const MipChain& chain,EnvironmentRenderer::Swatch* preview){
    GLuint tex=0;
    glGenTextures(1,&tex);glBindTexture(GL_TEXTURE_2D,tex);
    const char* ptr=chain.data.get();
    for(int level=0;level<chain.levels;level++){
        int w=std::max(chain.width>>level,1),bytes=std::max(w,4)*std::max(w,4);
        glCompressedTexImage2D(GL_TEXTURE_2D,level,chain.srgb?Bc7Srgb:Bc7,w,w,0,bytes,ptr);
        if(preview && w==128){
            preview->size=chain.original;
            glGenTextures(1,&preview->thumbnail);
            glBindTexture(GL_TEXTURE_2D,preview->thumbnail);
            glCompressedTexImage2D(GL_TEXTURE_2D,0,Bc7,w,w,0,bytes,ptr);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_SWIZZLE_A,GL_ONE);
            filter2D();
            glBindTexture(GL_TEXTURE_2D,tex);
        }
        ptr+=bytes;
    }
    filter2D(true,true);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAX_LEVEL,chain.levels-1);
    static const float anisotropy = []() {
        float limit = 1;
        if (extension("GL_EXT_texture_filter_anisotropic") || extension("GL_ARB_texture_filter_anisotropic"))
            glGetFloatv(MaxAnisotropyLimit, &limit);
        return std::min(limit, 8.f);
    }();
    if (anisotropy > 1) glTexParameterf(GL_TEXTURE_2D, MaxAnisotropy, anisotropy);
    return tex;
}

struct Frustum {
    vec4 planes[6];
    explicit Frustum(mat4 m) {
        m = glm::transpose(m);
        for (int i = 0; i < 3; i++) {
            planes[i * 2] = m[3] + m[i];
            planes[i * 2 + 1] = m[3] - m[i];
        }
    }
    bool contains(const Group& g) const {
        for (auto p : planes) {
            vec3 q = glm::mix(g.lower, g.upper, glm::greaterThan(vec3(p), vec3(0)));
            if (glm::dot(vec3(p), q) + p.w < 0) return false;
        }
        return true;
    }
};

float halton(int n, int base) {
    float x = 0, t = 1;
    while (n) {
        t /= base;
        x += t * (n % base);
        n /= base;
    }
    return x;
}
} // namespace

void EnvironmentRenderer::Target::init(int width, int height, bool withDepth, bool depthOnly) {
    release();
    w = width;
    h = height;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    if (!depthOnly) {
        color = texture(w, h, GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color, 0);
    } else {
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
    }
    if (withDepth || depthOnly) {
        depth = texture(w, h, GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth, 0);
        if (depthOnly) {
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
        }
    }
    checkTarget();
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void EnvironmentRenderer::Target::begin() const {
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glViewport(0, 0, w, h);
}

void EnvironmentRenderer::Target::release() {
    if (depth) glDeleteTextures(1, &depth);
    if (color) glDeleteTextures(1, &color);
    if (fbo) glDeleteFramebuffers(1, &fbo);
    *this = {};
}

EnvironmentRenderer::~EnvironmentRenderer() {
    for(auto& set:clothMaps) glDeleteTextures(3,set.data());
    handMap.release();
    if(rigMotion)glDeleteTextures(1,&rigMotion);
    for (const auto& item:icons) glDeleteTextures(1,&item.second);
    for (auto& swatch : previews)
        glDeleteTextures(1, &swatch.thumbnail);
    for (const auto& item : textures)
        glDeleteTextures(3, item.second.data());
    for (auto& t : histories)
        t.release();
    for (auto& t : meters)
        t.release();
    for (auto& t : bloom)
        t.release();
    sunMap.release();
    spotMap.release();
    mirror.release();
    volume.release();
    GLuint tex[] = {gi, moment, panorama, signs};
    glDeleteTextures(4, tex);
    glDeleteTextures(GLsizei(probes.size()), probes.data());
    if (vao) glDeleteVertexArrays(1, &vao);
    if (vbo) glDeleteBuffers(1, &vbo);
    if (ebo) glDeleteBuffers(1, &ebo);
    if (pointSampler) glDeleteSamplers(1, &pointSampler);
}

std::vector<Shader*> EnvironmentRenderer::shaders() {
    std::vector<Shader*> list{&surface, &sky, &depthShader, &dust, &air, &resolve, &downsample, &exposure, &lens};
    if(rig){list.push_back(&rig->paint);list.push_back(&rig->depth);}
    return list;
}

bool EnvironmentRenderer::reload(string& error) {
    bool ok = true;
    for (Shader* shader : shaders()) {
        string message;
        if (!shader->reloadFromFiles(&message)) {
            ok = false;
            error += message + "\n";
        }
    }
    bakeDirty = true;
    historyValid = false;
    return ok;
}

void EnvironmentRenderer::loadSky() {
    int w = 0, h = 0, n = 0;
    const auto path = (root / "day.hdr").u8string();
    std::unique_ptr<float, decltype(&stbi_image_free)> raw(stbi_loadf(path.c_str(), &w, &h, &n, 3),
                                                           stbi_image_free);
    if (!raw) throw std::runtime_error("Cannot decode " + path);
    // Find the solar azimuth and meter a band of upper sky in the real panorama.
    float brightest = 0;
    double mean = 0;
    int count = 0;
    for (int y = 0; y < h / 2; ++y)
        for (int x = 0; x < w; ++x) {
            auto p = raw.get() + 3 * (y * w + x);
            float l = p[0] * .2126f + p[1] * .7152f + p[2] * .0722f;
            if (l > brightest) {
                brightest = l;
                skyRotation = float(x) / w;
            }
            if (y > h / 6 && y < h * 4 / 11) {
                mean += std::log(std::max(l, .000001f));
                ++count;
            }
        }
    skyRotation -= std::atan2(header.sunDirection.z, header.sunDirection.x) / 6.2831853f;
    skyGain = 1.27f / std::exp(float(mean / std::max(1, count)));
    for (int i = 0; i < w * h * 3; ++i)
        raw.get()[i] = std::min(raw.get()[i] * skyGain, 64.f);
    panorama = texture(w, h, GL_RGB16F, GL_RGB, GL_FLOAT, raw.get());
    glGenerateMipmap(GL_TEXTURE_2D);
    filter2D(true);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    auto mask = (root / "signs.png").u8string();
    std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> atlas(stbi_load(mask.c_str(), &w, &h, &n, 4),
                                                               stbi_image_free);
    if (!atlas) throw std::runtime_error("Cannot decode " + mask);
    signs = texture(w, h, GL_SRGB8_ALPHA8, GL_RGBA, GL_UNSIGNED_BYTE, atlas.get());
    glGenerateMipmap(GL_TEXTURE_2D);
    filter2D(true);
}

bool EnvironmentRenderer::load(const string& path, unsigned int screenQuad, bool editable,
                               const std::function<void(float)>& progress,int textureLimit) try {
    materialLimit=std::clamp(textureLimit,512,16384);
    quad = screenQuad;
    root = fs::u8path(path).parent_path();
    if (!extension("GL_ARB_texture_compression_bptc"))
        throw std::runtime_error("The environment requires BC7 / ARB_texture_compression_bptc.");
    const string dir = "shaders/environment/";
    const string full = "shaders/fullscreen.vert";
    if (!surface.loadFromFiles("PBR", dir + "surface.vert", dir + "surface.frag") ||
        !sky.loadFromFiles("HDR sky", full, dir + "sky.frag") ||
        !depthShader.loadFromFiles("Sun & spot", dir + "depth.vert", dir + "depth.frag") ||
        !dust.loadFromFiles("Dust", dir + "dust.vert", dir + "dust.frag") ||
        !air.loadFromFiles("Air & occlusion", full, dir + "air.frag") ||
        !resolve.loadFromFiles("Reprojection", full, dir + "resolve.frag") ||
        !downsample.loadFromFiles("Lens scatter", full, dir + "downsample.frag") ||
        !exposure.loadFromFiles("Light meter", full, dir + "meter.frag") ||
        !lens.loadFromFiles("Sensor", full, dir + "lens.frag"))
        return false;

    if(progress)progress(.042f);
    AssetStream in(fs::u8path(path));
    if (!in.read(reinterpret_cast<char*>(&header), sizeof(header)) || std::memcmp(header.magic, "FEN1", 4) ||
        !header.vertices || !header.indices || !header.materials || header.vertices > 16000000 ||
        header.indices > 64000000 || header.groups > 200000 || header.materials > 4096 ||
        header.lights > 4096 || header.atlasWidth > 8192 || header.atlasHeight > 8192 || !header.atlasWidth ||
        !header.atlasHeight)
        throw std::runtime_error("Bad environment header or missing file: " + path);
    readArray(in, materials, header.materials);
    readArray(in, groups, header.groups);
    readArray(in, lamps, header.lights);
    for (auto& group : groups) {
        if (group.material >= header.materials || group.count > header.indices ||
            group.first > header.indices - group.count || group.count % 3)
            throw std::runtime_error("Invalid environment group");
    }
    glGenVertexArrays(1, &vao);
    glBindVertexArray(vao);
    {
        std::vector<Vertex> v;
        std::vector<U32> f;
        readArray(in, v, header.vertices);
        if(progress) {progress(.108f);glBindVertexArray(vao);}
        readArray(in, f, header.indices);
        if (*std::max_element(f.begin(), f.end()) >= v.size())
            throw std::runtime_error("Invalid environment indices");
        glGenBuffers(1, &vbo);
        glGenBuffers(1, &ebo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, v.size() * sizeof(Vertex), v.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, f.size() * sizeof(U32), f.data(), GL_STATIC_DRAW);
        auto attr = [](int loc, int size, GLenum format, bool normalized, size_t offset) {
            glEnableVertexAttribArray(loc);
            glVertexAttribPointer(loc, size, format, normalized, sizeof(Vertex),
                                  reinterpret_cast<void*>(offset));
        };
        attr(0, 3, GL_FLOAT, false, offsetof(Vertex, position));
        attr(1, 4, GL_INT_2_10_10_10_REV, true, offsetof(Vertex, normal));
        attr(2, 2, GL_FLOAT, false, offsetof(Vertex, uv));
        attr(3, 4, GL_UNSIGNED_BYTE, true, offsetof(Vertex, tint));
        attr(4, 2, GL_UNSIGNED_SHORT, true, offsetof(Vertex, chart));
        attr(5, 4, GL_HALF_FLOAT, false, offsetof(Vertex, irradiance));
        attr(6, 4, GL_UNSIGNED_BYTE, true, offsetof(Vertex, direction));
        glBindVertexArray(0);
        pieces->load(fs::u8path(path).replace_extension(".fparts"),v,f,groups,materials,editable);
    }
    if(progress)progress(.159f);
    glActiveTexture(GL_TEXTURE0);
    {
        int w = header.atlasWidth, h = header.atlasHeight;
        std::vector<uint16_t> light;
        std::vector<uint8_t> dirMap;
        readArray(in, light, w * h * 4);
        readArray(in, dirMap, w * h * 4);
        gi = texture(w, h, GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT, light.data());
        moment = texture(w, h, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, dirMap.data());
    }
    if(progress)progress(.194f);
    struct Request {
        fs::path file;
        Id* texture;
        Swatch* tile;
        std::future<MipChain> data;
    };
    std::vector<Request> requests;
    const char* channels[]={"_c.dds","_n.dds","_m.dds"};
    if(editable && fs::is_regular_file(root/"Range.frig")){
        rig=std::make_unique<ViewRig>();
        rig->load(root);
    }
    if(rig && fs::exists(root/"RigMaps")){
        const char* names[]={"fabric_leather_01","cotton_jersey","denim_fabric","fabric_leather_02"};
        for(int i=0;i<4;i++)for(int j=0;j<3;j++)
            requests.push_back({root/"RigMaps"/(string(names[i])+channels[j]),&clothMaps[i][j],nullptr,{}});
    }
    previews.reserve(materials.size()+5);
    auto require=[&](const std::string& key){
        if(key=="-" || textures.count(key))return;
        if(key.empty() || key.find_first_not_of("abcdefghijklmnopqrstuvwxyz_0123456789")!=string::npos)
            throw std::runtime_error("Invalid environment material ID");
        auto& handle=textures[key];
        previews.push_back({key});
        for(int i=0;i<3;i++)requests.push_back({root/"PBR"/(key+channels[i]),&handle[i],
                                               i==0?&previews.back():nullptr,{}});
    };
    for(auto& material:materials){material.maps[sizeof(material.maps)-1]='\0';require(material.maps);}
    for(auto key:{"painted_concrete","concrete_floor_damaged_01","red_brick_plaster_patch_02",
                  "cracked_concrete_02","concrete_floor_worn_001"})require(key);
    // Keep requests in disk order on rotating drives. The window bounds
    // resident CPU data even for a directory containing multiple 8K sets.
    AssetQueue io(1);
    auto issue=[&](size_t i){
        if(i>=requests.size())return;
        requests[i].data=io.enqueue([name=requests[i].file,limit=materialLimit]{return decodeDDS(name,limit);});
    };
    constexpr size_t window=3;
    for(size_t n=0;n<window;n++)issue(n);
    loadSky();
    for(size_t i=0;i<requests.size();i++){
        auto& r=requests[i];
        auto fraction=.21f+.71f*float(i)/float(requests.size());
        if(progress){
            while(r.data.wait_for(std::chrono::milliseconds(15))!=std::future_status::ready)progress(fraction);
            progress(fraction);
        }
        *r.texture=uploadDDS(r.data.get(),r.tile);
        issue(i+window);
    }
    for(const auto& m:materials)bindings.push_back(m.maps[0]=='-'?Maps{}:textures.at(m.maps));
    if(progress)progress(.934f);
    std::sort(previews.begin(), previews.end(), [](const auto& a, const auto& b) {
        return a.size != b.size ? a.size > b.size : a.name < b.name;
    });
    sunMap.init(SunSize, SunSize, true, true);
    spotMap.init(1536, 1536, true, true);
    glGenSamplers(1, &pointSampler);
    glSamplerParameteri(pointSampler, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glSamplerParameteri(pointSampler, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glSamplerParameteri(pointSampler, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(pointSampler, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    vec3 center(0, 3.8f, -2.f);
    sunVP = glm::ortho(-34.f, 34.f, -23.f, 23.f, 1.f, 134.f) *
            glm::lookAt(center + header.sunDirection * 70.f, center, vec3(0, 1, 0));
    std::cout << "Flux environment: " << path << " (" << header.indices / 3 << " triangles, "
              << textures.size() << " PBR sets, " << header.atlasWidth << " x " << header.atlasHeight
              << " light atlas)\n";
    return true;
} catch (const std::exception& e) {
    std::cerr << "[Environment] " << e.what() << std::endl;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return false;
}

void EnvironmentRenderer::prepareCatalog() {
    if(catalogReady || !pieces->size()) return;
    catalogReady=true;
    Shader shader;
    if (!shader.loadFromFiles("Model previews","shaders/environment/surface.vert","shaders/environment/thumbnail.frag")) return;
    Target tile;
    tile.init(192,168,true);
    tile.begin();
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glClearColor(.104f,.114f,.126f,1);
    shader.use();
    shader.setMat4("objectMatrix",mat4(1));
    shader.setMat3("objectNormal",glm::mat3(1));
    shader.setVec3("objectTint",vec3(1));
    shader.setVec2("tiling",glm::vec2(1));
    shader.setInt("albedo",0);
    glBindVertexArray(vao);
    for(int key:pieces->palette()) {
        auto& p=*pieces->get(key);
        glActiveTexture(GL_TEXTURE0);
        GLuint color=texture(tile.w,tile.h,GL_RGBA8,GL_RGBA,GL_UNSIGNED_BYTE);
        icons.emplace(key,color);
        glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,color,0);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        vec3 bounds=(p.upper-p.lower)*.5f;
        auto angle=glm::normalize(bounds.z>bounds.x*1.6f ? vec3(1,.51f,.53f):vec3(.62f,.48f,1));
        if(std::strcmp(p.category,"Signs")==0) {
            if(bounds.x<.002f) angle=vec3(1,.05f,0);
            if(bounds.z<.002f) angle=vec3(0,.05f,1);
        }
        mat4 pose=glm::lookAt(p.center()+angle*(glm::length(bounds)+1.f),p.center(),vec3(0,1,0));
        auto radius=glm::abs(vec3(pose[0]))*bounds.x+glm::abs(vec3(pose[1]))*bounds.y+glm::abs(vec3(pose[2]))*bounds.z;
        float w=std::max(radius.x,radius.y*tile.w/tile.h)*1.12f, h=w*tile.h/tile.w;
        shader.setMat4("vp",glm::ortho(-w,w,-h,h,.01f,180.f)*pose);
        shader.setVec3("eyeDir",angle);
        pieces->visitMesh(key,[&](U32 first,U32 count,U32 groupIndex){
            int idx=groups[groupIndex].material;
            auto kind=materials[idx].surface;
            GLuint map=kind==Stencil?signs:bindings[idx][0];
            bind2D(0,map);
            shader.setBool("textured",map!=0);
            shader.setBool("mask",kind==Stencil||kind==Foliage);
            submitElements(GL_TRIANGLES,count,GL_UNSIGNED_INT,reinterpret_cast<void*>(size_t(first)*4));
        });
    }
    glBindVertexArray(0);
    glBindFramebuffer(GL_FRAMEBUFFER,0);
    tile.release();
}

void EnvironmentRenderer::resize(int w, int h) {
    if (width == w && height == h) return;
    width = w;
    height = h;
    if(rigMotion){
        glDeleteTextures(1,&rigMotion);
        rigMotion=0;
    }
    mirror.init(std::max(1, w / 2), std::max(1, h / 2), true);
    volume.init(std::max(1, w / 2), std::max(1, h / 2));
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    for (auto& t : histories)
        t.init(w, h);
    for (auto& t : meters)
        t.init(1, 1);
    for (auto& t : bloom) {
        w = std::max(1, w / 2);
        h = std::max(1, h / 2);
        t.init(w, h);
    }
    historyValid = false;
}

void EnvironmentRenderer::fullscreen() const {
    glBindVertexArray(quad);
    submitArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}

void EnvironmentRenderer::drawSelection(int part)const{
    glBindVertexArray(vao);
    pieces->visitMesh(part,[&](U32 first,U32 count,U32){
        submitElements(GL_TRIANGLES,count,GL_UNSIGNED_INT,reinterpret_cast<void*>(size_t(first)*sizeof(U32)));
    });
    glBindVertexArray(0);
}

void EnvironmentRenderer::sync(const World& world) {
    if (pieces->sync(world,groups)) {
        historyValid=false;
        shadowsDirty=true;
        // Moving a handle should not re-render all 36 reflection faces on every mouse event.
        refreshAfter=time+.30f;
    }
    lightCount=0;
    for (const auto& obj:world.getObjects()) {
        if (!obj.light.enabled || !world.isGloballyActive(obj.id)) continue;
        auto& l=obj.light;
        liveLights[lightCount]=vec4(world.getWorldPosition(obj.id),std::max(l.range,.01f));
        liveColors[lightCount]=vec4(l.color*l.intensity,float(l.type));
        liveDirections[lightCount]=vec4(world.getWorldForward(obj.id),std::cos(glm::radians(l.spotCutoffDeg)));
        if (++lightCount==int(liveLights.size())) break;
    }
}

void EnvironmentRenderer::bindReceiver(Shader& program,bool torch)const{
    program.setInt("illumination",3);
    program.setVec3("lightPos",header.sunDirection);
    program.setVec3("lightColor",liveSun);
    program.setFloat("lightIntensity",3.14159265f);
    program.setFloat("skyMaxLod",8.f);
    program.setBool("localTorch",torch);
    // Sample depth directly for receiver-plane PCF. The environment also uses
    // hardware depth comparison via a second sampler on the same image.
    bind2D(0,sunMap.depth);glBindSampler(0,pointSampler);
    program.setInt("torchDepth",4);
    if(torch){
        program.setMat4("torchVP",spotVP);
        program.setVec3("torchPosition",torchPosition);
        program.setVec3("torchDirection",torchDirection);
        bind2D(4,spotMap.depth);glBindSampler(4,pointSampler);
    }
}

void EnvironmentRenderer::bindProbe(Shader& program,const vec3& origin)const{
    const int i=probeAt(origin);
    glActiveTexture(GL_TEXTURE5);
    glBindTexture(GL_TEXTURE_CUBE_MAP,probes[i]);
    program.setVec3("probeCenter",rooms[i].center);
    program.setVec3("probeLower",rooms[i].lower);
    program.setVec3("probeUpper",rooms[i].upper);
}

void EnvironmentRenderer::shadow(const Target& target, const mat4& matrix) {
    target.begin();
    glClear(GL_DEPTH_BUFFER_BIT);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.3f, 1.8f);
    depthShader.use();
    depthShader.setMat4("vp", matrix);
    depthShader.setInt("albedo", 0);
    glBindVertexArray(vao);
    Frustum bounds(matrix);
    int last = -1;
    bind2D(0, 0);
    int instance=-2;
    for (const auto& g : pieces->batches()) {
        U32 type = materials[g.material].surface;
        if (type == Stencil || type == Glass || type == Emitter || !bounds.contains(g)) continue;
        auto* piece=pieces->getInstance(g.instance);
        if(piece && !piece->castsShadow) continue;
        if (instance!=g.instance) {
            instance=g.instance;
            depthShader.setMat4("objectMatrix",piece?piece->model:mat4(1));
        }
        if (last != int(g.material)) {
            depthShader.setBool("cutout", type == Foliage);
            if (type == Foliage) bind2D(0, bindings[g.material][0]);
            last = g.material;
        }
        submitElements(GL_TRIANGLES, g.count, GL_UNSIGNED_INT, reinterpret_cast<void*>(size_t(g.first) * 4));
    }
    glBindVertexArray(0);
    owner->drawCasters(matrix);
    glDisable(GL_POLYGON_OFFSET_FILL);
}

void EnvironmentRenderer::geometry(const mat4& matrix, const vec3& origin, int pass,
                                   const RenderSettings& s) {
    const bool reflected = pass == MirrorPass;
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DEPTH_TEST);
    sky.use();
    sky.setMat4("invVP", glm::inverse(matrix));
    sky.setVec3("camera", origin);
    sky.setFloat("azimuth", skyRotation);
    sky.setInt("sky", 7);
    bind2D(7, panorama);
    fullscreen();

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glFrontFace(reflected ? GL_CW : GL_CCW);
    auto setup=[&](Shader& program){
        program.use();
        program.setMat4("vp", matrix);
        program.setMat4("sunVP", sunVP);
        program.setMat4("spotVP", spotVP);
        program.setMat4("mirrorVP", mirrorVP);
        program.setVec3("camera", origin);
        program.setVec4("ignition",rig && pass!=ProbePass?rig->ignition:vec4(0));
        program.setVec3("sunDir", header.sunDirection);
        program.setVec3("sun", header.sunlight*s.sunTint*s.sunPower);
        program.setBool("sunShadows",s.shadowsEnabled);
        program.setMat3("sunNormal",glm::transpose(glm::inverse(glm::mat3(sunVP))));
        program.setInt("diagnostic",pass==MainPass?s.diagnostic:0);
        program.setBool("screenReflections",pass==MainPass && s.screenReflections);
        program.setVec3("torchPos", torchPosition);
        program.setVec3("torchDir", torchDirection);
        program.setBool("flashlight", s.flashlight && pass != ProbePass);
        program.setBool("reflections", s.planarReflections && pass == MainPass);
        program.setInt("pass", pass);
        program.setFloat("time", time);
        program.setFloat("uTime", time);
        program.setInt("lightCount",lightCount);
        if (lightCount) {
            glUniform4fv(program.location("liveLights"),lightCount,&liveLights[0][0]);
            glUniform4fv(program.location("liveColors"),lightCount,&liveColors[0][0]);
            glUniform4fv(program.location("liveDirections"),lightCount,&liveDirections[0][0]);
        }
        program.setFloat("samplePhase", s.fxaaEnabled && pass == MainPass ? float(frame % 16) : 0.f);
        auto sampler = [&](const char* name, int slot, GLuint tex) {
            program.setInt(name, slot);
            bind2D(slot, tex);
        };
        program.setInt("baseMap", 0);
        program.setInt("normalMap", 1);
        program.setInt("ormMap", 2);
        sampler("irradianceMap", 3, gi);
        sampler("directionMap", 4, moment);
        sampler("sunMap", 5, sunMap.depth);
        sampler("mirrorMap", 6, pass == MainPass ? mirror.color : 0);
        sampler("shadowDepth", 7, sunMap.depth);
        glBindSampler(7, pointSampler);
        program.setInt("paintMap", 8);
        program.setInt("paintN", 9);
        sampler("grunge", 10, textures.at("concrete_floor_damaged_01")[0]);
        program.setInt("room", 11);
        glActiveTexture(GL_TEXTURE11);
        glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
        sampler("signs", 12, signs);
        sampler("grungeN", 13, textures.at("concrete_floor_damaged_01")[1]);
        program.setInt("brick", 14);
        sampler("spotMap", 15, spotMap.depth);
    };
    Shader* active=&surface;
    setup(*active);
    glBindVertexArray(vao);
    Frustum bounds(matrix);
    int last = -1;
    int overlay = -1;
    int currentProbe = -1;
    int instance=-2;
    // The cooker sorts by material. Window glass is rendered after every opaque
    // batch, with depth writes disabled, including in the reflected scene.
    for (int layer = 0; layer <= 1; ++layer) {
        if (layer) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
        }
        for (const auto& group : pieces->batches()) {
            const Material& m = materials[group.material];
            auto* piece=pieces->getInstance(group.instance);
            if(!bounds.contains(group) || (reflected && (m.surface==Pavement || group.upper.y<.001f)))continue;
            auto* graph=piece && !piece->graph.empty()?owner->materialFor(piece->graph):nullptr;
            bool customGraph=graph && graph->environmentShader;
            if((m.surface==Glass && !customGraph)!=bool(layer))continue;
            auto* drawShader=customGraph?graph->environmentShader.get():&surface;
            if(drawShader!=active){
                active=drawShader;
                setup(*active);
                if(customGraph)owner->bindMaterial(*graph,false,true);
                // The shared slots, matrices and local probe all belong to the previous program.
                glBindVertexArray(vao);
                instance=-2;last=overlay=currentProbe=-1;
            }
            if (instance!=group.instance) {
                instance=group.instance;
                active->setMat4("objectMatrix",piece?piece->model:mat4(1));
                active->setBool("useBakedLight",s.bakedLighting && (!piece || piece->model==mat4(1)));
                active->setMat3("objectNormal",piece?glm::transpose(glm::mat3(piece->inverse)):glm::mat3(1));
                active->setVec3("objectTint",piece?piece->tint:vec3(1));
                active->setVec2("tiling",piece?piece->tiling:glm::vec2(1));
                last=-1;
            }
            if (pass != ProbePass) {
                int next = probeAt((group.lower+group.upper)*.5f);
                if (currentProbe != next) {
                    currentProbe = next;
                    glActiveTexture(GL_TEXTURE11);
                    glBindTexture(GL_TEXTURE_CUBE_MAP, probes[next]);
                    active->setVec3("probeCenter", rooms[next].center);
                    active->setVec3("probeLower", rooms[next].lower);
                    active->setVec3("probeUpper", rooms[next].upper);
                }
            }
            if (last != int(group.material)) {
                last = group.material;
                auto custom = piece && !piece->surface.empty() ? textures.find(piece->surface) : textures.end();
                const Maps& maps = custom!=textures.end()?custom->second:bindings[last];
                for (int i = 0; i < (customGraph?1:3); i++)
                    bind2D(i, maps[i]);
                // Reuse three texture slots for different sets of secondary
                // layers. GL 3.3 guarantees 16 fragment texture units.
                const int next = m.surface == Pavement || m.surface == Yard;
                if (!customGraph && overlay != next) {
                    overlay = next;
                    auto& detail = textures.at(overlay ? "cracked_concrete_02" : "painted_concrete");
                    bind2D(8, detail[0]);
                    bind2D(9, detail[1]);
                    bind2D(14, textures.at(overlay ? "concrete_floor_worn_001"
                                                   : "red_brick_plaster_patch_02")[0]);
                }
                active->setBool("cutWire", m.surface == Foliage &&
                                               std::strcmp(m.maps, "modular_chainlink_fence_wire") == 0);
                active->setVec4("coeff", custom!=textures.end()?vec4(1,1,1,0):vec4(m.roughness, m.metallic, m.relief, m.emission));
                active->setInt("kind", custom!=textures.end()?0:m.surface);
            }
            submitElements(GL_TRIANGLES, group.count, GL_UNSIGNED_INT,
                           reinterpret_cast<void*>(size_t(group.first) * sizeof(U32)));
        }
    }
    glBindSampler(7, 0);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glFrontFace(GL_CCW);
    glActiveTexture(GL_TEXTURE0);
}

void EnvironmentRenderer::generateProbes(const RenderSettings& s) {
    static_assert(std::size(rooms) == std::tuple_size<decltype(probes)>::value);
    if (!probes[0]) glGenTextures(GLsizei(probes.size()), probes.data());
    const vec3 dirs[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    const vec3 ups[] = {{0, -1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0, -1, 0}, {0, -1, 0}};
    Target capture;
    capture.init(ProbeSize, ProbeSize, true);
    capture.begin();
    for (size_t n = 0; n < probes.size(); ++n) {
        GLuint probe = probes[n];
        glBindTexture(GL_TEXTURE_CUBE_MAP, probe);
        for (int i = 0; i < 6; ++i)
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB16F, ProbeSize, ProbeSize, 0, GL_RGB,
                         GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        for (int a : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T, GL_TEXTURE_WRAP_R})
            glTexParameteri(GL_TEXTURE_CUBE_MAP, a, GL_CLAMP_TO_EDGE);
        const vec3 center = rooms[n].center;
        for (int i = 0; i < 6; ++i) {
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + i,
                                   probe, 0);
            checkTarget();
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            mat4 pv = glm::perspective(glm::radians(90.f), 1.f, .04f, 180.f) *
                      glm::lookAt(center, center + dirs[i], ups[i]);
            geometry(pv, center, ProbePass, s);
        }
        glBindTexture(GL_TEXTURE_CUBE_MAP, probe);
        glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    capture.release();
    glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
}

void EnvironmentRenderer::drawDust() {
    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glDepthMask(GL_FALSE);
    dust.use();
    dust.setMat4("vp", vp);
    dust.setMat4("sunVP", sunVP);
    dust.setVec3("eye", eye);
    dust.setVec3("sunDirection", header.sunDirection);
    dust.setFloat("time", time);
    dust.setFloat("height", float(height));
    dust.setInt("shadowMap", 0);
    bind2D(0, sunMap.depth);
    glBindVertexArray(quad);
    submitArrays(GL_POINTS, 0, 4900);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_BLEND);
    glDisable(GL_PROGRAM_POINT_SIZE);
}

void EnvironmentRenderer::draw(const RenderSettings& settings, const Camera& cam, mat4& projection,
                               const mat4& view, int w, int h, GLuint hdr, float clock) {
    resize(w, h);
    time = clock;
    diagnostic=settings.diagnostic;
    glm::vec3 direct=header.sunlight*settings.sunTint*settings.sunPower;
    if(glm::length(direct-liveSun)>.0001f)refreshAfter=time+.2f;
    liveSun=direct;
    if (glm::length(eye - cam.Position) > 1.3f) historyValid = false;
    eye = cam.Position;
    // History stores the resolved, non-jittered pixel grid. Applying the
    // sampling offset as motion would blur a still camera on every frame.
    stableVP = projection * view;
    if (settings.fxaaEnabled) {
        int n = (frame % 16) + 1;
        projection[2][0] += (halton(n, 2) * 2 - 1) / w;
        projection[2][1] += (halton(n, 3) * 2 - 1) / h;
    }
    vp = projection * view;
    mirrorVP = vp * glm::scale(mat4(1), vec3(1, -1, 1));
    torchPosition = eye + cam.Right * .088f - cam.Up * .108f;
    torchDirection = cam.Front;
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    if(rig)rig->update(glm::inverse(view),historyValid);
    if(rig && rig->visible && settings.shadowsEnabled){
        if(!handMap.depth){
            handMap.init(1024,1024,false,true);
            bind2D(0,handMap.depth);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_COMPARE_MODE,GL_NONE);
        }
        const vec3 sun=glm::normalize(header.sunDirection);
        const vec3 anchor=glm::mix(eye,vec3(rig->ignition),.48f)-vec3(0,.086f,0);
        const auto axis=std::abs(sun.y)>.96f?vec3(1,0,0):vec3(0,1,0);
        const float d=rig->pose.model?.718f:.534f;
        handLight=glm::ortho(-d,d,-d,d,.05f,3.55f)*glm::lookAt(anchor+sun*1.8f,anchor,axis);
        handMap.begin();
        glDepthMask(GL_TRUE);
        glClear(GL_DEPTH_BUFFER_BIT);
        rig->depth.use();
        rig->depth.setMat4("vp",handLight);
        rig->draw(rig->depth);
    }
    if (bakeDirty || shadowsDirty || owner->castersChanged || probeSun != settings.shadowsEnabled) {
        shadow(sunMap, sunVP);
        shadowsDirty=false;
    }
    if (probeBaked!=settings.bakedLighting) {
        probeBaked=settings.bakedLighting;
        historyValid=false;
        bakeDirty=true;
    }
    if (bakeDirty || probeSun!=settings.shadowsEnabled || (refreshAfter>=0 && time>refreshAfter)) {
        generateProbes(settings);
        refreshAfter=-1;
        probeSun = settings.shadowsEnabled;
        bakeDirty = false;
    }
    if (settings.flashlight) {
        spotVP = glm::perspective(glm::radians(63.f), 1.f, .045f, 26.f) *
                 glm::lookAt(torchPosition, torchPosition + torchDirection, cam.Up);
        shadow(spotMap, spotVP);
    }
    if(FrameMetrics::active)FrameMetrics::active->mark(FrameMetrics::Geometry);
    if (settings.planarReflections) {
        mirror.begin();
        glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);
        geometry(mirrorVP, eye * vec3(1, -1, 1), MirrorPass, settings);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        bind2D(0, mirror.color);
        filter2D(true);
        glGenerateMipmap(GL_TEXTURE_2D);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, hdr);
    glViewport(0, 0, w, h);
    geometry(vp, eye, MainPass, settings);
    if(rig && rig->visible)drawRig(settings);
    if (!diagnostic && settings.volumetricEnabled && settings.shadowsEnabled && settings.fogDensity > 0.f) drawDust();
    glDisable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
}

void EnvironmentRenderer::drawRig(const RenderSettings& settings){
    if(!rigMotion)rigMotion=texture(width,height,GL_RGBA16F,GL_RGBA,GL_HALF_FLOAT);
    glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT1,GL_TEXTURE_2D,rigMotion,0);
    const GLenum targets[]={GL_COLOR_ATTACHMENT0,GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2,targets);
    constexpr GLfloat zero[4]={};
    glClearBufferfv(GL_COLOR,1,zero);

    auto& paint=rig->paint;
    paint.use();
    paint.setMat4("lastVP",historyValid?previousVP:stableVP);
    paint.setMat4("stableVP",stableVP);
    paint.setMat4("vp",vp);
    paint.setMat4("sunVP",sunVP);
    paint.setVec3("eye",eye);
    paint.setVec3("sunDir",header.sunDirection);
    paint.setVec3("sun",settings.shadowsEnabled?liveSun:vec3(0));
    paint.setInt("diagnostic",diagnostic);
    paint.setVec3("torchDir",torchDirection);
    paint.setBool("torch",settings.flashlight);
    paint.setVec4("ignition",rig->ignition);
    paint.setBool("scans",clothMaps[0][0]!=0);
    paint.setBool("localShadow",settings.shadowsEnabled);
    paint.setMat4("handLight",handLight);
    auto sampler=[&](int unit,const char* name,GLuint map){
        paint.setInt(name,unit);
        bind2D(unit,map);
    };
    sampler(0,"shadowMap",sunMap.depth);
    sampler(2,"leatherBase",clothMaps[0][0]);
    sampler(3,"leatherN",clothMaps[0][1]);
    sampler(4,"leatherM",clothMaps[0][2]);
    sampler(5,"clothBase",clothMaps[2][0]);
    sampler(6,"clothN",clothMaps[2][1]);
    sampler(7,"clothM",clothMaps[2][2]);
    sampler(8,"handDepth",handMap.depth);
    sampler(9,"liningBase",clothMaps[1][0]);
    sampler(10,"liningN",clothMaps[1][1]);
    sampler(11,"liningM",clothMaps[1][2]);
    sampler(12,"soleBase",clothMaps[3][0]);
    sampler(13,"soleN",clothMaps[3][1]);
    sampler(14,"soleM",clothMaps[3][2]);
    const auto* wood=materialMaps("rough_wood");
    sampler(15,"wood",wood?(*wood)[0]:0);
    const int room=probeAt(eye);
    paint.setInt("probe",1);
    paint.setFloat("exterior",room==5?1.f:0.f);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_CUBE_MAP,probes[room]);
    rig->draw(paint);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT1,GL_TEXTURE_2D,0,0);
}

void EnvironmentRenderer::finish(const RenderSettings& settings, GLuint color, GLuint depth, GLuint target) {
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DEPTH_TEST);
    auto now = frame % 2, old = 1 - now;
    auto sample = [](Shader& shader, const char* name, int slot, GLuint tex) {
        shader.setInt(name, slot);
        bind2D(slot, tex);
    };
    volume.begin();
    air.use();
    sample(air, "depthMap", 0, depth);
    sample(air, "sunMap", 1, sunMap.depth);
    air.setMat4("invVP", glm::inverse(vp));
    air.setMat4("sunVP", sunVP);
    air.setVec3("eye", eye);
    air.setVec3("sunDir", header.sunDirection);
    air.setInt("sampleCount", settings.volumetricEnabled && settings.shadowsEnabled
                                  ? std::clamp(settings.volumetricSteps, 8, 96)
                                  : 0);
    air.setFloat("radius", settings.ssaoRadius);
    air.setFloat("occlusion", settings.ssaoEnabled || diagnostic==5 ? settings.ssaoIntensity : 0.f);
    air.setFloat("phase", float(frame % 16));
    fullscreen();

    histories[now].begin();
    resolve.use();
    sample(resolve, "hdr", 0, color);
    sample(resolve, "depthMap", 1, depth);
    sample(resolve, "air", 2, volume.color);
    sample(resolve, "history", 3, histories[old].color);
    resolve.setBool("movingRig",rig && rig->visible);
    if(rig && rig->visible)sample(resolve,"rigMotion",4,rigMotion);
    resolve.setMat4("invVP", glm::inverse(stableVP));
    resolve.setMat4("previousVP", historyValid ? previousVP : stableVP);
    resolve.setVec3("eye", eye);
    resolve.setVec3("sun", header.sunlight*settings.sunTint*settings.sunPower);
    resolve.setInt("diagnostic",settings.diagnostic);
    resolve.setMat4("nowVP",stableVP);
    resolve.setFloat("ssrAmount",settings.screenReflections?settings.reflectStrength:0.f);
    resolve.setFloat("scattering", settings.volumetricIntensity);
    resolve.setFloat("density", settings.fogDensity);
    resolve.setBool("accumulate", historyValid && settings.fxaaEnabled);
    fullscreen();

    GLuint image = histories[now].color;
    downsample.use();
    for (size_t i = 0; i < bloom.size(); ++i) {
        bloom[i].begin();
        sample(downsample, "inputMap", 0, i == 0 ? image : bloom[i - 1].color);
        downsample.setBool("firstLevel", i == 0);
        fullscreen();
    }
    meters[now].begin();
    exposure.use();
    sample(exposure, "averageMap", 0, bloom.back().color);
    sample(exposure, "previous", 1, meters[old].color);
    exposure.setFloat("dt", std::clamp(time - lastTime, .001f, .1f)*settings.adaptation);
    exposure.setBool("reset", !historyValid);
    fullscreen();

    glBindFramebuffer(GL_FRAMEBUFFER, target);
    glViewport(0, 0, width, height);
    lens.use();
    sample(lens, "imageMap", 0, image);
    sample(lens, "meter", 1, meters[now].color);
    for (size_t i = 0; i < bloom.size(); ++i) {
        auto name = "level" + std::to_string(i);
        sample(lens, name.c_str(), int(2 + i), bloom[i].color);
    }
    sample(lens, "depthMap", 7, depth);
    lens.setBool("movingRig",rig && rig->visible);
    if(rig && rig->visible)sample(lens,"rigMotion",8,rigMotion);
    lens.setMat4("previousFromCurrent", previousVP * glm::inverse(stableVP));
    const float dt = time - lastTime;
    float shutter = historyValid && settings.bodyLens && dt > .0001f && dt < .1f
                        ? std::clamp(.001f * settings.shutterMs / dt, 0.f, 1.f)
                        : 0.f;
    lens.setFloat("shutter", shutter);
    lens.setFloat("ev", settings.exposure);
    bindCameraEffects(lens,settings);
    lens.setBool("autoExposure",settings.autoExposure);
    lens.setFloat("vignette", settings.bodyLens ? settings.vignetteStrength : 0.f);
    lens.setFloat("barrel", settings.bodyLens ? settings.fisheye : 0.f);
    lens.setFloat("ca", settings.bodyLens ? settings.chromaticAberration : 0.f);
    lens.setFloat("grain", settings.bodyLens ? settings.filmGrain : 0.f);
    lens.setFloat("time", time);
    fullscreen();
    previousVP = stableVP;
    historyValid = true;
    lastTime = time;
    frame = (frame + 1) % 65536;
    glActiveTexture(GL_TEXTURE0);
}
} // namespace Flux
