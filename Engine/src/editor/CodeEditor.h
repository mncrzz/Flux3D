#pragma once
#include "editor/CodeBuffer.h"
#include <string>
#include <vector>
#include <memory>
#include <filesystem>
#include <cstdint>
struct ImFont;

namespace Flux {
class ProjectManager;
class RenderSystem;
class LuaEngine;
class Shader;

class CodeEditor {
public:
    explicit CodeEditor(bool glsl=false);
    void openLua(const std::string& file,ProjectManager&,LuaEngine&);
    void show(ImFont*,ProjectManager&,LuaEngine&,RenderSystem&);
    bool dirty() const;
    bool focused() const{return ownsKeys;}
    void beginFrame(){ownsKeys=false;}
    bool saveAll(LuaEngine&,RenderSystem&);
    void reset();
    bool createRequested=false,popoutRequested=false;
    void reveal(int line);
    void selectScript(const std::string& name){toOpen=name;}
    static std::string initialText(int type);
    static bool verify(LuaEngine&);
    std::string lastError;
private:
    struct Document {
        explicit Document(bool shader):buffer(shader){}
        CodeBuffer buffer;
        std::string name,path,origin,program,note;
        bool vertex=false,problem=false,external=false,crlf=false,bom=false;
        int line=0;
        std::filesystem::file_time_type stamp{};
        uint64_t checked=0;
        double changedAt=0,checkedAt=0;
        float scrollY=0,scrollX=0;
    };
    bool glsl=false,ownsKeys=false,requestFocus=false,revealCaret=false;
    bool findBar=false,replaceBar=false,findFocus=false,goBar=false,goFocus=false,caseSensitive=false;
    bool scrolling=false,completion=false;
    int goLine=1,selected=0,pendingClose=-1,suggestIndex=0;
    int focusRequest=0;
    size_t dragAnchor=0,wordStart=0;
    float zoom=1.f;
    double blink=0;
    std::string toOpen;
    char findText[192]{},replaceText[192]{};
    std::vector<std::unique_ptr<Document>> docs;
    std::vector<std::string> suggestions;
    std::vector<CodeBuffer::Token> spans;
    std::vector<size_t> matches;
    uint64_t matchRevision=0;
    Document* matchDoc=nullptr;
    Document& active(){return *docs.at(selected);}
    void select(int slot);
    void fileMenu(ProjectManager&,LuaEngine&,RenderSystem&);
    void openShader(Shader&,bool vertex);
    void checkDisk(Document&,bool force=false);
    bool write(Document&,LuaEngine&,RenderSystem&,bool applyOnly=false);
    void updateSymbols(Document&,LuaEngine&,bool force);
    void acceptSymbol(Document&,int);
    void drawText(Document&,ImFont*,LuaEngine&);
    void search(Document&);
    void searchStep(Document&,bool back);
    void navigate(Document&,int rows,LuaEngine&);
    void closeDialog(LuaEngine&,RenderSystem&);
    void lint(Document&,LuaEngine&);
    void status(Document&,std::string note,bool isError=false,int line=0);
};
} // namespace Flux
