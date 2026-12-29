#include "editor/StudioWidgets.h"
#include "editor/CodeEditor.h"
#include "project/ProjectManager.h"
#include "renderer/RenderSystem.h"
#include "renderer/Shader.h"
#include "scripting/LuaEngine.h"
#include <imgui.h>
#include <imgui_internal.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <sstream>
#include <cctype>
namespace fs=std::filesystem;
namespace Flux {
namespace {
using I=size_t;
static constexpr ImU32 foreground=IM_COL32(223,225,230,255),muted=IM_COL32(138,142,154,255),
    accent=IM_COL32(133,201,253,255),danger=IM_COL32(255,135,125,255),soft=IM_COL32(47,54,65,255);
static constexpr ImU32 codeColors[]={
    foreground,IM_COL32(202,167,241,255),IM_COL32(243,192,132,255),IM_COL32(173,210,152,255),
    IM_COL32(132,148,143,255),IM_COL32(139,201,247,255),IM_COL32(129,206,190,255),IM_COL32(222,160,119,255)
};
ImVec4 color(ImU32 x){return ImGui::ColorConvertU32ToFloat4(x);}
bool key(ImGuiKey k,bool repeat=false){return ImGui::IsKeyPressed(k,repeat);}
bool ident(char c){return std::isalnum((unsigned char)c) || c=='_';}
bool read(const std::string& path,std::string& value){
    std::ifstream in(fs::u8path(path),std::ios::binary);
    if(!in)return false;
    std::ostringstream stream;stream<<in.rdbuf();
    value=stream.str();return !in.bad();
}
fs::file_time_type modified(const std::string& path){
    std::error_code ec;
    auto time=fs::last_write_time(fs::u8path(path),ec);
    return ec?fs::file_time_type{}:time;
}
int shaderLine(const std::string& s){
    for(auto marker:{"0(","0:","1("}){
        auto at=s.find(marker);
        if(at!=s.npos){
            int n=std::atoi(s.c_str()+at+2);
            if(n>0)return n;
        }
    }
    return 0;
}
std::string lower(std::string s){
    for(auto& c:s)c=char(std::tolower((unsigned char)c));
    return s;
}
}
CodeEditor::CodeEditor(bool shader):glsl(shader){reset();}
std::string CodeEditor::initialText(int type){
    switch(type){
    case 1:return
        "local speed = 30\nlocal angle = 0\n\nfunction onStart(self)\n"
        "    local x, y, z = self.getRotation()\n    angle = y\nend\n\n"
        "function onUpdate(self, dt)\n    angle = (angle + speed * dt) % 360\n"
        "    local x, y, z = self.getRotation()\n    self.setRotation(x, angle, z)\nend\n";
    case 2:return
        "local elapsed = 0\nlocal amplitude = 0.3\nlocal baseY\n\n"
        "function onStart(self)\n    local x, y, z = self.getPosition()\n    baseY = y\nend\n\n"
        "function onUpdate(self, dt)\n    elapsed = elapsed + dt\n"
        "    local x, y, z = self.getPosition()\n    local height = baseY + math.sin(elapsed * 2) * amplitude\n"
        "    self.setPosition(x, height, z)\nend\n";
    case 3:return
        "-- Try a value here with Ctrl+Enter. Output appears in Console.\n"
        "local function smoothstep(t)\n    return t * t * (3 - 2 * t)\nend\n\n"
        "for step = 0, 4 do\n    local t = step / 4\n"
        "    print(string.format('%.2f    %.3f', t, smoothstep(t)))\nend\n";
    default:return "function onStart(self)\n    print(self.name)\nend\n\nfunction onUpdate(self, dt)\n\nend\n";
    }
}
void CodeEditor::reset(){
    docs.clear();matchDoc=nullptr;selected=0;pendingClose=-1;
    findBar=goBar=completion=ownsKeys=requestFocus=revealCaret=scrolling=false;
    toOpen.clear();focusRequest=0;lastError.clear();matches.clear();
    if(!glsl){
        auto d=std::make_unique<Document>(false);
        d->name="Scratch";d->buffer.load(initialText(3));
        docs.push_back(std::move(d));
    }
}
void CodeEditor::select(int slot){
    selected=slot;
    matchDoc=nullptr;completion=false;
    requestFocus=true;focusRequest=2;revealCaret=true;
}
void CodeEditor::reveal(int line){
    if(docs.empty())return;
    if(line>0)active().buffer.go(line);
    requestFocus=revealCaret=true;
}
bool CodeEditor::dirty()const{
    for(auto& d:docs)if(d->buffer.dirty())return true;
    return false;
}
void CodeEditor::status(Document& d,std::string note,bool error,int line){
    d.note=std::move(note);d.problem=error;d.line=line;
    if(error)lastError=d.name+(line?":"+std::to_string(line):"")+" "+d.note;
}
void CodeEditor::openLua(const std::string& file,ProjectManager& project,LuaEngine& lua){
    if(file.empty()){select(0);return;}
    auto name=fs::u8path(file);
    if(name.filename()!=name || name.extension()!=".lua")return;
    auto path=project.getScriptsDir()+"/"+file;
    for(int i=1;i<int(docs.size());++i)if(docs[i]->path==path){select(i);return;}
    std::string body;
    if(!read(path,body)){lua.appendLog("[Error] Cannot open "+path);return;}
    auto d=std::make_unique<Document>(false);
    d->name=file;d->path=path;
    d->crlf=body.find("\r\n")!=body.npos;d->bom=body.compare(0,3,"\xef\xbb\xbf")==0;
    d->buffer.load(std::move(body));d->stamp=modified(path);
    docs.push_back(std::move(d));select(int(docs.size()-1));
}
void CodeEditor::openShader(Shader& shader,bool vertex){
    auto path=vertex?shader.vertexPath:shader.fragmentPath;
    for(int i=0;i<int(docs.size());++i)if(docs[i]->origin==path){
        docs[i]->program=shader.name;select(i);return;
    }
    auto d=std::make_unique<Document>(true);
    d->vertex=vertex;d->program=shader.name;d->origin=path;
    d->name=fs::u8path(path).filename().u8string();d->path=Shader::overridePath(path);
    std::string source;
    if(!read(Shader::readPath(path),source))source=vertex?shader.vertexSource:shader.fragmentSource;
    d->buffer.load(std::move(source));d->stamp=modified(d->path);
    docs.push_back(std::move(d));select(int(docs.size()-1));
}
void CodeEditor::checkDisk(Document& d,bool force){
    if(d.path.empty())return;
    auto time=modified(d.path);
    if(!force && time==d.stamp)return;
    if(d.buffer.dirty() && !force){
        d.external=true;
        status(d,"Changed on disk. Copy your edits before reloading",true);
        return;
    }
    auto path=glsl?Shader::readPath(d.origin):d.path;
    std::string source;
    if(!read(path,source)){status(d,"Source file unavailable",true);return;}
    auto line=d.buffer.rowAt(d.buffer.caret());
    d.crlf=source.find("\r\n")!=source.npos;d.bom=source.compare(0,3,"\xef\xbb\xbf")==0;
    d.buffer.load(std::move(source));d.buffer.go(line+1);
    d.stamp=time;d.external=false;d.checked=0;
    status(d,"Reloaded from disk");
}
void CodeEditor::lint(Document& d,LuaEngine& lua){
    if(glsl || d.external)return;
    std::string error;int line=0;
    auto ok=lua.checkScript(d.buffer.value(),d.name,error,line);
    d.checked=d.buffer.revision;
    status(d,ok?"":error,!ok,line);
}
bool CodeEditor::write(Document& d,LuaEngine& lua,RenderSystem& renderer,bool applyOnly){
    auto& text=d.buffer.value();
    if(!glsl){
        lint(d,lua);
        if(d.problem)return false;
        if(&d==docs.front().get() && applyOnly){
            std::string error;
            if(!lua.runScript(text,&error)){status(d,error,true);return false;}
            status(d,"Ran in Console");return true;
        }
        if(d.path.empty()){status(d,"No active project",true);return false;}
    }
    if((!applyOnly || !glsl) && (d.external || modified(d.path)!=d.stamp)){
        checkDisk(d);if(d.external)return false;
    }
    if(glsl){
        bool applied=false;
        for(auto* shader:renderer.getEditableShaders()){
            if(!shader || (d.vertex?shader->vertexPath:shader->fragmentPath)!=d.origin)continue;
            auto& vs=d.vertex?text:shader->vertexSource;
            auto& fs=d.vertex?shader->fragmentSource:text;
            std::string error;
            if(!shader->compileFromSources(vs,fs,&error)){
                status(d,error,true,shaderLine(error));
                lua.appendLog("[Shader Error] "+d.name+" "+error);
                return false;
            }
            applied=true;
        }
        if(!applied){status(d,"Shader unavailable in this scene",true);return false;}
        renderer.resetHistory();
        if(applyOnly){status(d,"Preview applied");return true;}
    }
    std::string disk;
    if(d.bom)disk="\xef\xbb\xbf";
    if(d.crlf){for(char c:text){if(c=='\n')disk+='\r';disk+=c;}}
    else disk+=text;
    if(!ProjectManager::saveText(d.path,disk)){status(d,"Cannot save "+d.name,true);return false;}
    d.stamp=modified(d.path);d.buffer.markSaved();
    if(!glsl)lua.reloadScript(d.path);
    status(d,glsl?"Saved to project shaders":"Saved");
    lua.appendLog("[Saved] "+d.name);
    return true;
}
bool CodeEditor::saveAll(LuaEngine& lua,RenderSystem& renderer){
    for(int i=0;i<int(docs.size());++i){
        auto& d=*docs[i];
        if(d.buffer.dirty() && !write(d,lua,renderer)){
            select(i);
            reveal(d.line);
            return false;
        }
    }
    return true;
}

} // namespace Flux

namespace Flux {
void CodeEditor::updateSymbols(Document& d,LuaEngine& lua,bool force) {
    auto& b=d.buffer;const auto& text=b.value();
    auto pos=b.caret(),start=pos;
    while(start && ident(text[start-1]))--start;
    auto prefix=lower(text.substr(start,pos-start));
    std::string module;
    if(start && (text[start-1]=='.' || text[start-1]==':')){
        auto first=start-1;
        while(first && ident(text[first-1]))--first;
        module=text.substr(first,start-first-1);
    }
    completion=false;
    if(!force && prefix.size()<(module.empty()?3:0))return;
    if(glsl){
        suggestions={"vec2()","vec3()","vec4()","smoothstep()","texture()","textureLod()","normalize()",
                     "dot()","reflect()","length()","min()","max()","fract()","clamp()","sin()","cos()",
                     "dFdx()","dFdy()","mix()","mat3()","mat4()","float","uniform","sampler2D","FragColor",
                     "TexCoords","FragPos","Normal","viewPos","lightPos"};
    }else{
        suggestions=lua.symbols(module);
        if(module.empty()){
            for(auto name:{"self","local","function","return","end","then","else","elseif","false","true",
                "onStart(self)","onUpdate(self, dt)","onCollision(self, other)",
                "onCollisionEnter(self, other, contact)","onCollisionStay(self, other, contact)",
                "onCollisionExit(self, other, contact)","onTriggerEnter(self, other, contact)",
                "onTriggerStay(self, other, contact)","onTriggerExit(self, other, contact)"})suggestions.emplace_back(name);
        }
    }
    if(module.empty() && text.size()<200000){
        for(I i=0;i<text.size();){
            if(!ident(text[i]) || std::isdigit((unsigned char)text[i])){++i;continue;}
            I first=i;
            while(i<text.size() && ident(text[i]))++i;
            if(i-first>=3 && i-first<=48 && i!=pos)suggestions.push_back(text.substr(first,i-first));
        }
    }
    suggestions.erase(std::remove_if(suggestions.begin(),suggestions.end(),[&](const std::string& n){
        return lower(n).compare(0,prefix.size(),prefix)!=0 || (!force && lower(n)==prefix);
    }),suggestions.end());
    std::sort(suggestions.begin(),suggestions.end());
    suggestions.erase(std::unique(suggestions.begin(),suggestions.end()),suggestions.end());
    completion=!suggestions.empty();suggestIndex=0;wordStart=start;
}
void CodeEditor::acceptSymbol(Document& d,int n){
    if(n<0 || n>=int(suggestions.size()))return;
    auto& b=d.buffer;
    auto text=suggestions[n];
    const bool fn=text.size()>=2 && text.substr(text.size()-2)=="()";
    const bool hasParen=b.caret()<b.value().size() && b.value()[b.caret()]=='(';
    if(fn && hasParen)text.resize(text.size()-2);
    b.replace(wordStart,b.caret(),text);
    if(fn && !hasParen)b.point(b.caret()-1);
    completion=false;requestFocus=revealCaret=true;
}
void CodeEditor::navigate(Document& d,int page,LuaEngine& lua) {
    auto& io=ImGui::GetIO();
    auto& b=d.buffer;
    auto old=b.caret();auto revision=b.revision;
    bool ctrl=io.KeyCtrl,shift=io.KeyShift;
    if(ctrl && key(ImGuiKey_Space)){updateSymbols(d,lua,true);return;}
    if(completion){
        if(key(ImGuiKey_Escape)){completion=false;return;}
        if(key(ImGuiKey_UpArrow,true)){suggestIndex=std::max(0,suggestIndex-1);return;}
        if(key(ImGuiKey_DownArrow,true)){suggestIndex=std::min(int(suggestions.size()-1),suggestIndex+1);return;}
        if(!ctrl && (key(ImGuiKey_Enter) || key(ImGuiKey_Tab))){acceptSymbol(d,suggestIndex);return;}
    }
    if(ctrl && key(ImGuiKey_A))b.select(0,b.value().size());
    if(ctrl && key(ImGuiKey_Z,true))b.undo(shift);
    if(ctrl && key(ImGuiKey_Y,true))b.undo(true);
    if(ctrl && key(ImGuiKey_D))b.duplicate();
    if(ctrl && key(ImGuiKey_Slash))b.comment();
    if(ctrl && (key(ImGuiKey_C) || key(ImGuiKey_X))){
        if(!b.selected())b.selectLine(b.rowAt(b.caret()));
        ImGui::SetClipboardText(b.selection().c_str());
        if(key(ImGuiKey_X))b.insert("");
    }
    if(ctrl && key(ImGuiKey_V))if(auto p=ImGui::GetClipboardText())b.insert(p);
    if(key(ImGuiKey_Backspace,true))b.erase(true,ctrl);
    if(key(ImGuiKey_Delete,true))b.erase(false,ctrl);
    if(!ctrl && key(ImGuiKey_Tab,true))b.indent(shift);
    if(!ctrl && (key(ImGuiKey_Enter,true) || key(ImGuiKey_KeypadEnter,true)))b.enter();
    using M=CodeBuffer::Motion;
    const std::pair<ImGuiKey,M> moves[]={{ImGuiKey_LeftArrow,M::Left},{ImGuiKey_RightArrow,M::Right},
        {ImGuiKey_UpArrow,M::Up},{ImGuiKey_DownArrow,M::Down},{ImGuiKey_Home,M::Home},
        {ImGuiKey_End,M::End},{ImGuiKey_PageUp,M::PageUp},{ImGuiKey_PageDown,M::PageDown}};
    for(auto [k,m]:moves)if(key(k,true))b.move(m,shift,ctrl,page);
    if(old!=b.caret() || b.revision!=revision)completion=false;
    if(!ctrl || io.KeyAlt){
        for(auto c:io.InputQueueCharacters) {
            if(c<32 || c==127 || (c>=0xe000 && c<=0xf8ff))continue;
            char s[5]={};
            int n=ImTextCharToUtf8(s,c);
            if(n>0)b.type(std::string(s,n));
            if(c<128 && (ident(char(c)) || c=='.' || c==':'))updateSymbols(d,lua,false);
            else completion=false;
        }
    }
    if(old!=b.caret() || revision!=b.revision){blink=ImGui::GetTime();revealCaret=true;}
}
void CodeEditor::searchStep(Document& d,bool back){
    auto& b=d.buffer;
    if(matches.empty())return;
    auto it=std::lower_bound(matches.begin(),matches.end(),back?b.first():b.last());
    I at=back?(it==matches.begin()?matches.back():*std::prev(it)):(it==matches.end()?matches.front():*it);
    b.select(at,at+std::strlen(findText));revealCaret=true;
}
void CodeEditor::search(Document& d){
    auto& b=d.buffer;
    auto& io=ImGui::GetIO();
    bool entered=false;
    if(goBar){
        ImGui::SetNextItemWidth(138);
        if(goFocus){ImGui::SetKeyboardFocusHere();goFocus=false;}
        if(ImGui::InputInt("##line",&goLine,0,0,ImGuiInputTextFlags_EnterReturnsTrue) ||
           (ImGui::SameLine(),ImGui::Button("Go to line"))){
            reveal(std::clamp(goLine,1,b.rows()));goBar=false;
        }
        ImGui::SameLine();
        if(ImGui::Button("Close##go") || key(ImGuiKey_Escape)){goBar=false;requestFocus=true;}
    }
    if(!findBar)return;
    ImGui::SetNextItemWidth(std::clamp(ImGui::GetContentRegionAvail().x*.29f,96.f,300.f));
    if(findFocus){ImGui::SetKeyboardFocusHere();findFocus=false;}
    entered=ImGui::InputTextWithHint("##find","Find",findText,sizeof(findText),
                                    ImGuiInputTextFlags_AutoSelectAll|ImGuiInputTextFlags_EnterReturnsTrue);
    bool changed=ImGui::IsItemEdited();
    ImGui::SameLine();
    changed|=Studio::toggle("Aa",&caseSensitive);
    if(changed || matchRevision!=b.revision || matchDoc!=&d){
        matches=b.find(findText,caseSensitive);
        matchDoc=&d;matchRevision=b.revision;
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%zu",matches.size());ImGui::SameLine();
    if(ImGui::Button("Prev"))searchStep(d,true);
    ImGui::SameLine();
    if(ImGui::Button("Next") || entered || key(ImGuiKey_F3))searchStep(d,io.KeyShift);
    ImGui::SameLine();
    if(ImGui::Button(replaceBar?"Hide":"Replace"))replaceBar=!replaceBar;
    ImGui::SameLine();
    if(ImGui::SmallButton("Close##search") || key(ImGuiKey_Escape)){
        findBar=false;matches.clear();matchDoc=nullptr;requestFocus=true;
    }
    if(findBar && replaceBar){
        ImGui::SetNextItemWidth(std::clamp(ImGui::GetContentRegionAvail().x*.29f,96.f,300.f));
        ImGui::InputTextWithHint("##replace","Replace with",replaceText,sizeof(replaceText));
        ImGui::SameLine();
        if(ImGui::Button("Replace one") && !matches.empty()){
            if(!std::binary_search(matches.begin(),matches.end(),b.first()) ||
               b.last()-b.first()!=std::strlen(findText))searchStep(d,false);
            b.insert(replaceText);revealCaret=true;
        }
        ImGui::SameLine();
        if(ImGui::Button("Replace all")){b.replaceAll(findText,replaceText,caseSensitive);revealCaret=true;}
    }
}
} // namespace Flux

namespace Flux {
void CodeEditor::drawText(Document& d,ImFont* font,LuaEngine& lua){
    auto& io=ImGui::GetIO();
    auto& b=d.buffer;
    ImGui::PushStyleColor(ImGuiCol_ChildBg,IM_COL32(22,23,26,255));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{0,0});
    ImGui::PushID(&d);
    ImGui::PushFont(font,15.f*zoom);
    const float cw=std::max(1.f,ImGui::CalcTextSize("0").x),h=std::ceil(ImGui::GetFontSize()*1.42f);
    const float gutter=24+cw*std::max(3,int(std::to_string(b.rows()).size()));
    ImGui::SetNextWindowContentSize({gutter+cw*(b.widest+5),16+h*(b.rows()+1)});
    bool visible=ImGui::BeginChild("Source",{-1,0},0,ImGuiWindowFlags_HorizontalScrollbar|ImGuiWindowFlags_NoNavInputs);
    if(visible){
        auto* dl=ImGui::GetWindowDrawList();
        const auto clip=ImGui::GetCurrentWindow()->InnerRect;
        const auto start=clip.Min,end=clip.Max;
        const float left=start.x+gutter,top=start.y+8-ImGui::GetScrollY(),x0=left-ImGui::GetScrollX();
        const int page=std::max(1,int((end.y-start.y)/h)-1);
        auto mouse=io.MousePos;
        bool hover=ImGui::IsWindowHovered() && clip.Contains(mouse);
        if(hover){
            ImGui::SetMouseCursor(mouse.x<left?ImGuiMouseCursor_Arrow:ImGuiMouseCursor_TextInput);
            if(io.KeyCtrl && io.MouseWheel)zoom=std::clamp(zoom+.075f*io.MouseWheel,.75f,1.8f);
        }
        const int n=std::min(int(suggestions.size()),6);
        const int lo=std::max(0,std::min(suggestIndex-3,int(suggestions.size())-n));
        ImRect menu;
        bool hitMenu=false;
        if(completion && n>0){
            float w=std::min(std::max(100.f,end.x-left),std::max(208.f,28*cw));
            auto pos=ImVec2(std::clamp(x0+cw*b.column(wordStart),left,std::max(left,end.x-w)),top+(1+b.rowAt(b.caret()))*h+2);
            if(pos.y+h*n>end.y && pos.y-h*(n+1)>start.y)pos.y-=h*(n+1)+4;
            menu={pos,{pos.x+w,pos.y+h*n+8}};
            hitMenu=hover && menu.Contains(mouse);
            if(hitMenu && ImGui::IsMouseClicked(0))acceptSymbol(d,lo+std::clamp(int((mouse.y-pos.y-4)/h),0,n-1));
        }
        if(!ImGui::IsMouseDown(0))scrolling=false;
        if(hover && !hitMenu && ImGui::IsMouseClicked(0)){
            int r=std::clamp(int((mouse.y-top)/h),0,b.rows()-1);
            auto at=b.at(r,std::max(0,int(std::round((mouse.x-x0)/cw))));
            if(mouse.x<left || ImGui::GetMouseClickedCount(0)>=3)b.selectLine(r);
            else if(ImGui::IsMouseDoubleClicked(0))b.selectWord(at);
            else {b.point(at,io.KeyShift);scrolling=true;}
            requestFocus=true;completion=false;
            blink=ImGui::GetTime();
        }else if(scrolling && ImGui::IsMouseDragging(0,1)){
            int r=int(std::floor((mouse.y-top)/h));
            b.point(b.at(r,std::max(0,int(std::round((mouse.x-x0)/cw)))),true);
            revealCaret=true;
        }
        if(requestFocus && !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel)){
            ImGui::SetWindowFocus();requestFocus=false;
        }
        ownsKeys=ImGui::IsWindowFocused() && !ImGui::IsAnyItemActive();
        if(ownsKeys){
            ImGui::SetNextFrameWantCaptureKeyboard(true);
            auto rev=b.revision;
            navigate(d,page,lua);
            if(b.revision!=rev){
                d.changedAt=ImGui::GetTime();
                if(!d.external)status(d,"");
            }
        }else completion=false;
        const int row=b.rowAt(b.caret());
        float caretX=x0+cw*b.column(b.caret()),caretY=top+row*h;
        if(revealCaret){
            if(caretX<left)ImGui::SetScrollX(ImGui::GetScrollX()+caretX-left-4*cw);
            else if(caretX+3*cw>end.x)ImGui::SetScrollX(ImGui::GetScrollX()+caretX+3*cw-end.x);
            if(caretY<start.y)ImGui::SetScrollY(ImGui::GetScrollY()+caretY-start.y-h);
            else if(caretY+h>end.y)ImGui::SetScrollY(ImGui::GetScrollY()+caretY+2*h-end.y);
            revealCaret=false;
        }
        dl->AddRectFilled(start,{left-8,end.y},IM_COL32(26,27,31,255));
        const int r0=std::max(0,int((start.y-top)/h)),r1=std::min(b.rows(),r0+page+4);
        const auto bracket=ownsKeys?b.matchingBracket():std::string::npos;
        const float offset=std::floor((h-ImGui::GetFontSize())*.5f);
        for(int r=r0;r<r1;++r){
            float y=top+r*h;
            bool issue=d.problem && r==d.line-1;
            if(issue || row==r)dl->AddRectFilled({start.x,y},{end.x,y+h},issue?IM_COL32(72,38,38,170):IM_COL32(51,56,66,119));
            if(issue)dl->AddCircleFilled({start.x+7,y+.5f*h},3,danger);
            auto num=std::to_string(r+1);
            dl->AddText({left-18-cw*num.size(),y+offset},issue?danger:row==r?foreground:muted,num.c_str());
            const auto body=b.row(r);
            const auto base=b.at(r,0),stop=base+body.size();
            dl->PushClipRect({left-1,start.y},end,true);
            auto highlight=[&](I a,I z,ImU32 fill){
                if(a>stop || z<=base)return;
                float px=x0+cw*b.column(std::max(a,base));
                float ex=x0+cw*(b.column(std::min(stop,z))+(z>stop?1:0));
                dl->AddRectFilled({px,y},{ex,y+h},fill,2);
            };
            if(findBar && matchDoc==&d && matchRevision==b.revision && !matches.empty()){
                for(auto it=std::lower_bound(matches.begin(),matches.end(),base);it!=matches.end() && *it<=stop;++it)
                    highlight(*it,*it+std::strlen(findText),IM_COL32(154,123,52,171));
            }
            if(bracket!=std::string::npos)highlight(bracket,bracket+1,IM_COL32(59,89,102,255));
            if(b.selected())highlight(b.first(),b.last(),IM_COL32(53,91,137,231));
            b.tokens(r,spans);
            int col=0;
            for(auto& t:spans){
                auto i=t.first;
                while(i<t.last && x0+cw*col<end.x){
                    if(body[i]=='\t'){col=(col+4)&~3;++i;continue;}
                    int firstCol=col;
                    auto from=i;
                    while(i<t.last && body[i]!='\t' && x0+cw*col<end.x){
                        if(x0+cw*(col+1)<left){from=i;firstCol=col;}
                        ++col;++i;
                        while(i<t.last && (static_cast<unsigned char>(body[i])&192)==128)++i;
                    }
                    if(i>from && x0+cw*col>=left)
                        dl->AddText({x0+cw*firstCol,y+offset},codeColors[int(t.style)],body.data()+from,body.data()+i);
                }
                if(x0+cw*col>=end.x)break;
            }
            dl->PopClipRect();
        }
        if(ownsKeys && caretX>=left && fmod(ImGui::GetTime()-blink,1.08)<.63)
            dl->AddRectFilled({caretX,caretY+1},{caretX+1.6f,caretY+h-1},accent);
        if(completion && n>0 && menu.GetWidth()>0){
            dl->AddRectFilled(menu.Min,menu.Max,IM_COL32(37,39,45,255),5);
            dl->AddRect(menu.Min,menu.Max,IM_COL32(76,80,89,255),5);
            dl->PushClipRect(menu.Min,menu.Max,true);
            for(int i=0;i<n;++i){
                const float y=menu.Min.y+4+i*h;
                if(i+lo==suggestIndex)dl->AddRectFilled({menu.Min.x+4,y},{menu.Max.x-4,y+h},IM_COL32(48,75,99,255),3);
                dl->AddText({menu.Min.x+10,y+offset},i+lo==suggestIndex?accent:foreground,suggestions[lo+i].c_str());
            }
            dl->PopClipRect();
        }
    }
    ImGui::EndChild();ImGui::PopFont();ImGui::PopID();ImGui::PopStyleVar();ImGui::PopStyleColor();
}

void CodeEditor::fileMenu(ProjectManager& project,LuaEngine& lua,RenderSystem& renderer){
    if(ImGui::Button(glsl?"Shader":"Open"))ImGui::OpenPopup("Sources");
    if(ImGui::BeginPopup("Sources")){
        if(glsl){
            for(auto* shader:renderer.getEditableShaders()){
                if(!shader || !ImGui::BeginMenu(shader->name.c_str()))continue;
                if(ImGui::MenuItem("Fragment"))openShader(*shader,false);
                if(ImGui::MenuItem("Vertex"))openShader(*shader,true);
                ImGui::EndMenu();
            }
        }else{
            if(ImGui::MenuItem("Scratch"))select(0);
            ImGui::Separator();
            for(auto& f:project.listAssets("Scripts"))
                if(fs::u8path(f).extension()==".lua" && ImGui::MenuItem(f.c_str()))openLua(f,project,lua);
        }
        ImGui::EndPopup();
    }
    if(!glsl){
        ImGui::SameLine();
        if(ImGui::Button("New"))createRequested=true;
    }
}
void CodeEditor::closeDialog(LuaEngine& lua,RenderSystem& renderer){
    if(pendingClose<0 || pendingClose>=int(docs.size()))return;
    auto& d=*docs[pendingClose];
    bool close=!d.buffer.dirty();
    if(!close){
        if(!ImGui::IsPopupOpen("Close file"))ImGui::OpenPopup("Close file");
        if(ImGui::BeginPopupModal("Close file",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
            ImGui::Text("Save changes to %s?",d.name.c_str());
            if(d.problem)ImGui::TextColored(color(danger),"%s",d.note.c_str());
            if(ImGui::Button("Save",{96,0}) && write(d,lua,renderer))close=true;
            ImGui::SameLine();if(ImGui::Button("Discard",{96,0}))close=true;
            ImGui::SameLine();if(ImGui::Button("Cancel",{96,0}) || key(ImGuiKey_Escape))pendingClose=-1;
            if(close || pendingClose<0)ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
    }
    if(close){
        docs.erase(docs.begin()+pendingClose);
        if(selected>=pendingClose && selected>0)--selected;
        if(!docs.empty())select(selected);
        pendingClose=-1;matchDoc=nullptr;
    }
}
void CodeEditor::show(ImFont* font,ProjectManager& project,LuaEngine& lua,RenderSystem& renderer){
    if(glsl && docs.empty()){
        const auto& programs=renderer.getEditableShaders();
        if(!programs.empty())openShader(*programs.front(),false);
        if(docs.empty()){ImGui::TextDisabled("No shaders in this scene");return;}
    }
    if(!glsl){
        auto& scratch=*docs.front();
        if(scratch.path.empty() && !project.getProject().rootDir.empty()){
            scratch.path=project.getProject().rootDir+"/Library/Scratch.lua";
            checkDisk(scratch);
        }
        if(!toOpen.empty()){openLua(toOpen,project,lua);toOpen.clear();}
    }
    auto& io=ImGui::GetIO();
    const bool focus=ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) && !ImGui::IsAnyItemActive();
    const bool ctrl=focus && io.KeyCtrl;
    ImGui::PushID(glsl?"GLSL":"Lua");
    fileMenu(project,lua,renderer);
    auto& doc=active();
    auto& b=doc.buffer;
    if(ImGui::GetTime()-doc.checkedAt>.75){
        checkDisk(doc);doc.checkedAt=ImGui::GetTime();
    }
    if(!glsl && doc.checked!=b.revision && ImGui::GetTime()-doc.changedAt>.26)lint(doc,lua);
    ImGui::SameLine();
    if(ImGui::Button("Save") || (ctrl && key(ImGuiKey_S)))write(doc,lua,renderer);
    ImGui::SetItemTooltip(glsl?"Save to project shaders   Ctrl+S":"Save and reload   Ctrl+S");
    if(glsl || selected==0){
        ImGui::SameLine();
        if(ImGui::Button(glsl?"Compile":"Run") || (ctrl && key(ImGuiKey_Enter)))write(doc,lua,renderer,true);
        ImGui::SetItemTooltip(glsl?"Preview without saving   Ctrl+Enter":"Run in Console   Ctrl+Enter");
        if(!glsl && lua.isUpdateActive()){
            ImGui::SameLine();
            if(ImGui::Button("Stop"))lua.setUpdateActive(false);
        }
    }
    ImGui::SameLine();
    if(ImGui::Button("Find") || (ctrl && (key(ImGuiKey_F) || key(ImGuiKey_H)))){
        if(b.selected() && b.last()-b.first()<sizeof(findText) && b.selection().find('\n')==std::string::npos)
            std::snprintf(findText,sizeof(findText),"%s",b.selection().c_str());
        findBar=findFocus=true;matchDoc=nullptr;replaceBar=ctrl && key(ImGuiKey_H);goBar=false;
    }
    ImGui::SetItemTooltip("Find   Ctrl+F    Replace   Ctrl+H");
    ImGui::SameLine();
    if(ImGui::Button("..."))ImGui::OpenPopup("Code actions");
    if(ImGui::BeginPopup("Code actions")){
        if(ImGui::MenuItem("Go to line","Ctrl+G")){goBar=goFocus=true;findBar=false;goLine=b.rowAt(b.caret())+1;}
        if(ImGui::MenuItem("Duplicate","Ctrl+D"))b.duplicate();
        if(ImGui::MenuItem("Toggle comment","Ctrl+/"))b.comment();
        if(ImGui::MenuItem("Suggest","Ctrl+Space")){requestFocus=true;updateSymbols(doc,lua,true);}
        ImGui::Separator();
        if(ImGui::MenuItem("Copy file path"))ImGui::SetClipboardText(doc.path.c_str());
        if(ImGui::MenuItem("Reload from disk",nullptr,false,!b.dirty()))checkDisk(doc,true);
        Studio::number("Text size",&zoom,.75f,1.8f,"%.2fx");
        ImGui::EndPopup();
    }
    if(ctrl && key(ImGuiKey_G)){goBar=goFocus=true;findBar=false;goLine=b.rowAt(b.caret())+1;}
    if(ctrl && key(ImGuiKey_W) && (selected || glsl))pendingClose=selected;
    if(ImGui::GetContentRegionAvail().x>160.f){
        char pos[80];std::snprintf(pos,sizeof(pos),"Ln %d    Col %d",b.rowAt(b.caret())+1,b.column(b.caret())+1);
        auto w=ImGui::CalcTextSize(pos).x;
        auto edge=ImGui::GetCursorPosX()+ImGui::GetContentRegionAvail().x;
        if(ImGui::GetItemRectMax().x+12<ImGui::GetWindowPos().x+edge-w){
            ImGui::SameLine(edge-w);ImGui::TextDisabled("%s",pos);
        }
    }
    if(ImGui::BeginTabBar("Documents",ImGuiTabBarFlags_FittingPolicyScroll|ImGuiTabBarFlags_Reorderable)){
        for(int i=0;i<int(docs.size());++i){
            auto& current=*docs[i];
            bool open=true;
            ImGuiTabItemFlags flags=current.buffer.dirty()?ImGuiTabItemFlags_UnsavedDocument:0;
            if(focusRequest && i==selected)flags|=ImGuiTabItemFlags_SetSelected;
            if(ImGui::BeginTabItem(current.name.c_str(),glsl || i!=0?&open:nullptr,flags)){
                if(selected!=i && !focusRequest){select(i);focusRequest=0;}
                ImGui::EndTabItem();
            }
            if(!open)pendingClose=i;
        }
        ImGui::EndTabBar();
        if(focusRequest)--focusRequest;
    }
    auto& current=active();
    search(current);
    if(current.external){
        if(ImGui::Button("Copy edits"))ImGui::SetClipboardText(current.buffer.value().c_str());
        ImGui::SameLine();if(ImGui::Button("Reload file"))ImGui::OpenPopup("Reload file?");
        ImGui::SameLine();
        if(ImGui::BeginPopupModal("Reload file?",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
            ImGui::TextUnformatted("Replace your edits with the version on disk?");
            if(ImGui::Button("Reload")){checkDisk(current,true);ImGui::CloseCurrentPopup();}
            ImGui::SameLine();if(ImGui::Button("Cancel"))ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
    }
    if(!current.note.empty()){
        if(current.line>0){
            if(ImGui::SmallButton(("Line "+std::to_string(current.line)).c_str()))reveal(current.line);
            ImGui::SameLine();
        }
        ImGui::TextColored(color(current.problem?danger:muted),"%s",current.note.substr(0,current.note.find('\n')).c_str());
        ImGui::SetItemTooltip("%s",current.note.c_str());
    }
    if(ImGui::GetContentRegionAvail().y>10.f)drawText(current,font,lua);
    closeDialog(lua,renderer);
    ImGui::PopID();
}
bool CodeEditor::verify(LuaEngine& lua){
    std::string err;int line=0;
    for(int i=0;i<4;i++)if(!lua.checkScript(initialText(i),"example.lua",err,line))return false;
    if(lua.checkScript("local x = 1\nreturn )","error.lua",err,line) || line!=2 || err.empty())return false;
    auto self=lua.symbols("self");
    return std::find(self.begin(),self.end(),"getPosition()")!=self.end();
}
} // namespace Flux
