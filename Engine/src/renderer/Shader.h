#pragma once

#include <glm/glm.hpp>
#include <string>
#include <unordered_map>

namespace Flux {

class Shader {
public:
    unsigned int ID = 0;
    std::string name;
    std::string vertexPath;
    std::string fragmentPath;
    std::string vertexSource;
    std::string fragmentSource;
    std::string lastError;
    static bool setProjectRoot(const std::string& assetRoot);
    static std::string overridePath(const std::string& resource);
    static std::string readPath(const std::string& resource);

    Shader() = default;
    ~Shader();

    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;

    bool loadFromFiles(const std::string& label, const std::string& vPath, const std::string& fPath, std::string* outError = nullptr);
    bool compileFromSources(const std::string& vSrc, const std::string& fSrc, std::string* outError = nullptr);
    bool reloadFromFiles(std::string* outError = nullptr);

    void use() const;
    int location(const std::string&) const;
    void setBool(const std::string& uniformName, bool value) const;
    void setInt(const std::string& uniformName, int value) const;
    void setFloat(const std::string& uniformName, float value) const;
    void setVec2(const std::string& uniformName, const glm::vec2& value) const;
    void setVec3(const std::string& uniformName, const glm::vec3& value) const;
    void setVec4(const std::string& uniformName, const glm::vec4& value) const;
    void setMat3(const std::string& uniformName, const glm::mat3& mat) const;
    void setMat4(const std::string& uniformName, const glm::mat4& mat) const;

private:
    mutable std::unordered_map<std::string,int> locations;
    bool checkCompileErrors(unsigned int handle, const std::string& type, std::string* outError);
};

} // namespace Flux
