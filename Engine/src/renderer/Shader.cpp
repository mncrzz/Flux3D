#include "renderer/Shader.h"
#include <glad/glad.h>
#include <fstream>
#include <sstream>
#include <iostream>
#include <filesystem>
#include <algorithm>
namespace fs=std::filesystem;

namespace Flux {
namespace { std::string projectShaderRoot; }
bool Shader::setProjectRoot(const std::string& root){
    auto dir=root.empty()?std::string{}:root+"/Shaders";
    if(projectShaderRoot==dir)return false;
    projectShaderRoot=dir;return true;
}
std::string Shader::overridePath(const std::string& resource){
    if(projectShaderRoot.empty() || resource.rfind("shaders/",0)!=0)return {};
    return projectShaderRoot+"/"+resource.substr(8);
}
std::string Shader::readPath(const std::string& resource){
    auto path=overridePath(resource);
    std::error_code ec;
    return !path.empty() && fs::is_regular_file(fs::u8path(path),ec)?path:resource;
}

Shader::~Shader() {
    if (ID != 0) {
        glDeleteProgram(ID);
        ID = 0;
    }
}

bool Shader::loadFromFiles(const std::string& label, const std::string& vPath, const std::string& fPath, std::string* outError) {
    name = label;
    vertexPath = vPath;
    fragmentPath = fPath;

    std::ifstream vFile(fs::u8path(readPath(vPath)));
    std::ifstream fFile(fs::u8path(readPath(fPath)));
    if (!vFile.is_open() || !fFile.is_open()) {
        lastError = "Failed to open shader files: " + vPath + " / " + fPath;
        if (outError) *outError = lastError;
        return false;
    }

    std::stringstream vStream, fStream;
    vStream << vFile.rdbuf();
    fStream << fFile.rdbuf();

    return compileFromSources(vStream.str(), fStream.str(), outError);
}

bool Shader::compileFromSources(const std::string& vSrc, const std::string& fSrc, std::string* outError) {
    lastError.clear();

    const char* vCode = vSrc.c_str();
    // Both HDR paths share the same lens code. Keep the include directive
    // intact in the editor buffer so hot reload and saving remain symmetric.
    const std::string include="#include \"camera.glsl\"";
    std::string expanded;
    if(auto pos=fSrc.find(include);pos!=std::string::npos){
        std::ifstream source(fs::u8path(readPath("shaders/camera.glsl")));
        if(!source){
            lastError="Missing shaders/camera.glsl";
            if(outError)*outError=lastError;
            return false;
        }
        std::ostringstream body;
        body<<source.rdbuf();
        expanded=fSrc;
        int nextLine=2+int(std::count(fSrc.begin(),fSrc.begin()+pos,'\n'));
        expanded.replace(pos,include.size(),"#line 1 1\n"+body.str()+"\n#line "+std::to_string(nextLine)+" 0");
    }
    const char* fCode = expanded.empty()?fSrc.c_str():expanded.c_str();

    unsigned int vertex = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vertex, 1, &vCode, nullptr);
    glCompileShader(vertex);
    if (!checkCompileErrors(vertex, "VERTEX", outError)) {
        glDeleteShader(vertex);
        return false;
    }

    unsigned int fragment = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fragment, 1, &fCode, nullptr);
    glCompileShader(fragment);
    if (!checkCompileErrors(fragment, "FRAGMENT", outError)) {
        glDeleteShader(vertex);
        glDeleteShader(fragment);
        return false;
    }

    unsigned int program = glCreateProgram();
    glAttachShader(program, vertex);
    glAttachShader(program, fragment);
    glLinkProgram(program);
    if (!checkCompileErrors(program, "PROGRAM", outError)) {
        glDeleteShader(vertex);
        glDeleteShader(fragment);
        glDeleteProgram(program);
        return false;
    }

    glDeleteShader(vertex);
    glDeleteShader(fragment);

    if (ID != 0) {
        glDeleteProgram(ID);
    }
    ID = program;
    locations.clear();
    vertexSource = vSrc;
    fragmentSource = fSrc;
    return true;
}

bool Shader::reloadFromFiles(std::string* outError) {
    if (vertexPath.empty() || fragmentPath.empty()) return false;
    return loadFromFiles(name, vertexPath, fragmentPath, outError);
}

void Shader::use() const {
    glUseProgram(ID);
}

int Shader::location(const std::string& uniform)const{
    auto it=locations.find(uniform);
    if(it!=locations.end())return it->second;
    int value=glGetUniformLocation(ID,uniform.c_str());
    locations.emplace(uniform,value);
    return value;
}

void Shader::setBool(const std::string& u, bool v) const {
    glUniform1i(location(u), static_cast<int>(v));
}

void Shader::setInt(const std::string& u, int v) const {
    glUniform1i(location(u), v);
}

void Shader::setFloat(const std::string& u, float v) const {
    glUniform1f(location(u), v);
}

void Shader::setVec2(const std::string& u, const glm::vec2& v) const {
    glUniform2fv(location(u), 1, &v[0]);
}

void Shader::setVec3(const std::string& u, const glm::vec3& v) const {
    glUniform3fv(location(u), 1, &v[0]);
}

void Shader::setVec4(const std::string& u, const glm::vec4& v) const {
    glUniform4fv(location(u), 1, &v[0]);
}

void Shader::setMat3(const std::string& u, const glm::mat3& m) const {
    glUniformMatrix3fv(location(u), 1, GL_FALSE, &m[0][0]);
}

void Shader::setMat4(const std::string& u, const glm::mat4& m) const {
    glUniformMatrix4fv(location(u), 1, GL_FALSE, &m[0][0]);
}

bool Shader::checkCompileErrors(unsigned int handle, const std::string& type, std::string* outError) {
    int success = 0;
    char infoLog[2048];
    if (type != "PROGRAM") {
        glGetShaderiv(handle, GL_COMPILE_STATUS, &success);
        if (!success) {
            glGetShaderInfoLog(handle, sizeof(infoLog), nullptr, infoLog);
            lastError = "[" + name + " " + type + "]\n" + std::string(infoLog);
            if (outError) *outError = lastError;
            std::cerr << lastError << std::endl;
            return false;
        }
    } else {
        glGetProgramiv(handle, GL_LINK_STATUS, &success);
        if (!success) {
            glGetProgramInfoLog(handle, sizeof(infoLog), nullptr, infoLog);
            lastError = "[" + name + " PROGRAM]\n" + std::string(infoLog);
            if (outError) *outError = lastError;
            std::cerr << lastError << std::endl;
            return false;
        }
    }
    return true;
}

} // namespace Flux
