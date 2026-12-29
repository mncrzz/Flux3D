#include "renderer/RenderSystem.h"
#include "core/AssetQueue.h"
#include <glad/glad.h>
#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include "stb_image.h"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <unordered_map>

namespace fs=std::filesystem;
namespace Flux {
namespace {
struct Pixels {
    std::shared_ptr<unsigned char> data;
    int width=0,height=0;
};
struct Primitive {
    std::vector<float> vertices;
    ModelMeshData raw;
    std::string diffuse;
};
struct MeshSource {
    std::vector<Primitive> pieces;
    std::unordered_map<std::string,Pixels> maps;
};
Pixels decodePixels(const unsigned char* ptr,int count,bool flip){
    Pixels image;
    int channels=0;
    stbi_set_flip_vertically_on_load_thread(flip);
    auto* p=stbi_load_from_memory(ptr,count,&image.width,&image.height,&channels,4);
    stbi_set_flip_vertically_on_load_thread(0);
    image.data.reset(p,stbi_image_free);
    return image;
}
Pixels loadImage(const std::string& path,bool flip=true){
    std::ifstream stream(fs::u8path(path),std::ios::binary|std::ios::ate);
    if(!stream)return {};
    std::streamsize size=stream.tellg();
    if(size<1 || size>std::numeric_limits<int>::max())return {};
    std::vector<unsigned char> bytes(static_cast<size_t>(size));
    stream.seekg(0);
    if(!stream.read(reinterpret_cast<char*>(bytes.data()),size))return {};
    return decodePixels(bytes.data(),static_cast<int>(size),flip);
}
MeshSource loadModel(const std::string& path){
    Assimp::Importer reader;
    // Bake the node transforms for the engine's static meshes. Each job has
    // its own Assimp importer and thread-local image conversion settings.
    const auto* scene=reader.ReadFile(path,aiProcess_Triangulate|aiProcess_GenSmoothNormals|
        aiProcess_PreTransformVertices|aiProcess_JoinIdenticalVertices|aiProcess_ImproveCacheLocality);
    if(!scene || !scene->mRootNode || (scene->mFlags&AI_SCENE_FLAGS_INCOMPLETE))
        throw std::runtime_error(reader.GetErrorString());
    auto dir=fs::u8path(path).parent_path();
    MeshSource src;
    for(unsigned m=0;m<scene->mNumMeshes;m++){
        auto* mesh=scene->mMeshes[m];
        if(!(mesh->mPrimitiveTypes&aiPrimitiveType_TRIANGLE))continue;
        Primitive part;
        part.vertices.reserve(mesh->mNumVertices*8);
        part.raw.positions.reserve(mesh->mNumVertices);
        for(unsigned i=0;i<mesh->mNumVertices;i++){
            const auto v=mesh->mVertices[i],n=mesh->HasNormals()?mesh->mNormals[i]:aiVector3D(0,1,0);
            const auto uv=mesh->HasTextureCoords(0)?mesh->mTextureCoords[0][i]:aiVector3D();
            part.vertices.insert(part.vertices.end(),{v.x,v.y,v.z,n.x,n.y,n.z,uv.x,uv.y});
            part.raw.positions.emplace_back(v.x,v.y,v.z);
            part.raw.lower=glm::min(part.raw.lower,part.raw.positions.back());
            part.raw.upper=glm::max(part.raw.upper,part.raw.positions.back());
        }
        part.raw.indices.reserve(mesh->mNumFaces*3);
        for(unsigned i=0;i<mesh->mNumFaces;i++){
            const auto& face=mesh->mFaces[i];
            if(face.mNumIndices==3)part.raw.indices.insert(part.raw.indices.end(),face.mIndices,face.mIndices+3);
        }
        if(part.raw.indices.empty())continue;
        if(mesh->mMaterialIndex<scene->mNumMaterials){
            auto* mat=scene->mMaterials[mesh->mMaterialIndex];
            aiString file;
            if(mat->GetTexture(aiTextureType_BASE_COLOR,0,&file)==AI_SUCCESS ||
               mat->GetTexture(aiTextureType_DIFFUSE,0,&file)==AI_SUCCESS){
                if(auto* embedded=scene->GetEmbeddedTexture(file.C_Str())){
                    part.diffuse=path+"#"+file.C_Str();
                    if(!src.maps.count(part.diffuse)){
                        if(embedded->mHeight==0)
                            src.maps[part.diffuse]=decodePixels(reinterpret_cast<const unsigned char*>(embedded->pcData),
                                                                int(embedded->mWidth),true);
                        else{
                            Pixels image;
                            image.width=int(embedded->mWidth);image.height=int(embedded->mHeight);
                            image.data.reset(new unsigned char[size_t(image.width)*image.height*4],
                                             std::default_delete<unsigned char[]>());
                            for(int y=0;y<image.height;y++)for(int x=0;x<image.width;x++){
                                auto v=embedded->pcData[(image.height-1-y)*image.width+x];
                                auto* dest=image.data.get()+(y*image.width+x)*4;
                                dest[0]=v.r;dest[1]=v.g;dest[2]=v.b;dest[3]=v.a;
                            }
                            src.maps[part.diffuse]=std::move(image);
                        }
                    }
                }else{
                    part.diffuse=(dir/fs::u8path(file.C_Str())).lexically_normal().generic_u8string();
                    if(!src.maps.count(part.diffuse))src.maps[part.diffuse]=loadImage(part.diffuse);
                }
            }
        }
        src.pieces.push_back(std::move(part));
    }
    return src;
}
GLuint uploadImage(const Pixels& image){
    if(!image.data)return 0;
    GLuint tex=0;
    glGenTextures(1,&tex);
    glBindTexture(GL_TEXTURE_2D,tex);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,image.width,image.height,0,GL_RGBA,GL_UNSIGNED_BYTE,image.data.get());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    return tex;
}
template<class T> bool ready(std::future<T>& f){return f.wait_for(std::chrono::milliseconds(0))==std::future_status::ready;}
}
class AssetImports {
public:
    AssetQueue jobs{2};
    std::unordered_map<std::string,std::future<Pixels>> images;
    std::unordered_map<std::string,std::future<MeshSource>> meshes;
};
size_t RenderSystem::pendingAssets()const{
    return imports?imports->images.size()+imports->meshes.size():0;
}
void RenderSystem::pumpImports(){
    if(!imports)return;
    const auto until=std::chrono::steady_clock::now()+std::chrono::microseconds(1900);
    for(auto it=imports->images.begin();it!=imports->images.end();){
        auto entry=it++;
        if(!ready(entry->second))continue;
        auto name=entry->first;
        getOrLoadTexture2D(name,true);
        if(std::chrono::steady_clock::now()>=until)return;
    }
    for(auto it=imports->meshes.begin();it!=imports->meshes.end();){
        auto entry=it++;
        if(!ready(entry->second))continue;
        auto name=entry->first;
        getOrLoadModel(name,true);
        if(std::chrono::steady_clock::now()>=until)return;
    }
}
unsigned int RenderSystem::getOrLoadTexture2D(const std::string& path,bool wait){
    if(path.empty())return 0;
    auto cached=textureCache.find(path);
    if(cached!=textureCache.end())return cached->second;
    if(!imports)imports=std::make_shared<AssetImports>();
    auto& jobs=imports->images;
    auto item=jobs.find(path);
    if(item==jobs.end()){
        if(!wait && jobs.size()>=8)return 0;
        item=jobs.emplace(path,imports->jobs.enqueue([path]{return loadImage(path);})).first;
    }
    if(!wait)return 0;
    auto f=std::move(item->second);jobs.erase(item);
    GLuint id=0;
    try{id=uploadImage(f.get());}
    catch(const std::exception& e){std::cerr<<"[Texture] "<<path<<" "<<e.what()<<std::endl;}
    textureCache[path]=id;return id;
}
const ModelAsset* RenderSystem::getOrLoadModel(const std::string& path,bool wait){
    if(path.empty())return nullptr;
    auto cached=modelCache.find(path);
    if(cached!=modelCache.end())return cached->second.failed?nullptr:&cached->second;
    if(!imports)imports=std::make_shared<AssetImports>();
    auto& jobs=imports->meshes;
    auto item=jobs.find(path);
    if(item==jobs.end()){
        if(!wait && jobs.size()>=3)return nullptr;
        item=jobs.emplace(path,imports->jobs.enqueue([path]{return loadModel(path);})).first;
    }
    if(!wait)return nullptr;
    auto future=std::move(item->second);jobs.erase(item);
    auto& asset=modelCache[path];
    MeshSource source;
    try{source=future.get();}
    catch(const std::exception& e){std::cerr<<"[Mesh] "<<path<<" "<<e.what()<<std::endl;}
    if(source.pieces.empty()){asset.failed=true;return nullptr;}
    for(auto& map:source.maps){
        if(!textureCache.count(map.first)){
            imports->images.erase(map.first);
            textureCache[map.first]=uploadImage(map.second);
        }
    }
    for(auto& piece:source.pieces){
        auto& mb=asset.meshes.emplace_back();
        auto& idx=piece.raw.indices;
        mb.indexCount=static_cast<unsigned>(idx.size());
        glGenVertexArrays(1,&mb.VAO);
        glGenBuffers(1,&mb.VBO);glGenBuffers(1,&mb.EBO);
        glBindVertexArray(mb.VAO);
        glBindBuffer(GL_ARRAY_BUFFER,mb.VBO);
        glBufferData(GL_ARRAY_BUFFER,piece.vertices.size()*sizeof(float),piece.vertices.data(),GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,mb.EBO);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*sizeof(unsigned),idx.data(),GL_STATIC_DRAW);
        for(int i=0;i<3;i++){
            glEnableVertexAttribArray(i);
            glVertexAttribPointer(i,i==2?2:3,GL_FLOAT,GL_FALSE,8*sizeof(float),
                                  reinterpret_cast<const void*>(size_t(i*3)*sizeof(float)));
        }
        glBindVertexArray(0);
        if(!piece.diffuse.empty())mb.diffuseTex=textureCache.at(piece.diffuse);
        asset.rawMeshes.push_back(std::move(piece.raw));
    }
    return &asset;
}
} // namespace Flux
