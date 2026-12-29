#include "editor/GraphEditor.h"
#include "editor/StudioWidgets.h"
#include "editor/History.h"
#include "project/ProjectManager.h"
#include "renderer/RenderSystem.h"
#include "scene/World.h"
#include <imgui.h>
#include <imgui_internal.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <utility>
namespace fs=std::filesystem;
namespace Flux {
namespace {
using MG=MaterialGraph;
using Kind=MG::Kind;
using Node=MG::Node;
using Type=MG::Type;
using P=glm::vec2;
constexpr ImU32 white=Studio::white,muted=Studio::muted,edge=IM_COL32(75,77,85,255),
    accent=Studio::accent,ink=Studio::label,canvasBg=IM_COL32(19,20,23,255),textErr=IM_COL32(255,144,131,255);
constexpr float width=196,header=36,row=32;
ImVec2 xy(P p){return {p.x,p.y};}
P pos(ImVec2 p){return {p.x,p.y};}
ImVec4 col(ImU32 c){return ImGui::ColorConvertU32ToFloat4(c);}
ImU32 signal(Type kind){
    if(kind==Type::Color)return IM_COL32(236,190,126,255);
    if(kind==Type::Vector)return IM_COL32(125,205,186,255);
    if(kind==Type::Value)return IM_COL32(150,185,225,255);
    return IM_COL32(189,191,202,255);
}
bool key(ImGuiKey k){return ImGui::IsKeyPressed(k,false);}
std::string stem(const std::string& path){return fs::u8path(path).stem().u8string();}
std::string location(const ProjectManager& p,const std::string& file){
    return p.getProject().rootDir+"/Assets/Materials/"+file;
}
auto modifiedAt(const std::string& path){
    std::error_code ec;
    auto t=fs::last_write_time(fs::u8path(path),ec);
    return ec?fs::file_time_type{}:t;
}
bool assignable(const SceneObject* o){
    return o && o->mesh.enabled && o->mesh.shape!=ObjectShape::Empty &&
           !(o->softbody.enabled && o->softbody.opacity<.985f);
}
float extra(const Node& n){
    if(n.kind==Kind::Image)return row;
    if(n.kind==Kind::Ramp)return 20;
    return 0;
}
float height(const Node& n){return header+(n.spec().count()?n.spec().count()*row+12:0)+extra(n);}
P portPos(const Node& n,int i){
    return n.pos+(i<0?P(width,header*.5f):P(0,header+6+row*(i+.5f)));
}
bool near(P a,P b,float radius){auto ab=a-b;return glm::dot(ab,ab)<radius*radius;}
void cable(ImDrawList* dl,P a,P b,ImU32 color,float thickness){
    float bend=std::clamp(std::abs(a.x-b.x)*.46f,38.f,162.f);
    auto h=P(bend,0);
    dl->AddBezierCubic(xy(a),xy(a+h),xy(b-h),xy(b),IM_COL32(11,11,13,170),thickness+2.6f);
    dl->AddBezierCubic(xy(a),xy(a+h),xy(b-h),xy(b),color,thickness);
}
void tip(const char* body){
    if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))ImGui::SetTooltip("%s",body);
}
}
void GraphEditor::reset(RenderSystem& renderer){
    renderer.setLiveMaterial("");
    *this=GraphEditor{};
}
void GraphEditor::open(const std::string& name){
    if(!name.empty() && file!=name)request=name;
    ImGui::SetWindowFocus("Shader Graph");
}
void GraphEditor::createFrom(const SceneObject& item){
    const auto& m=item.mesh;
    fromMesh=Graph::plain(m.albedo,m.roughness,m.metallic,m.emissionColor*m.emissionStrength);
    if(!m.texturePath.empty() || m.shape==ObjectShape::SetPiece){
        auto& source=fromMesh->nodes[1];
        source.kind=K::Albedo;
    }
    newName=item.name;
    request=":new";wantAssign=true;
    ImGui::SetWindowFocus("Shader Graph");
}
void GraphEditor::announce(const std::string& s){
    info=s;noticeUntil=ImGui::GetTime()+3.;
}
void GraphEditor::cancelMotion(){
    dragging=panning=false;wireNode=0;wirePort=-1;
}
void GraphEditor::beforeEdit(){if(!currentGesture)currentGesture=data;}
void GraphEditor::changed(bool shader){
    if(currentGesture){
        undoList.push_back(std::move(*currentGesture));
        if(undoList.size()>128)undoList.pop_front();
        currentGesture.reset();redoList.clear();
    }
    modified=data.serialize()!=saved;
    update|=shader;
}
void GraphEditor::finishEdit(){currentGesture.reset();}
void GraphEditor::undo(bool redo){
    auto& from=redo?redoList:undoList;
    auto& to=redo?undoList:redoList;
    if(from.empty())return;
    finishEdit();cancelMotion();
    to.emplace_back(std::move(data));data=std::move(from.back());from.pop_back();
    modified=data.serialize()!=saved;update=true;
    if(!data.get(selected))selected=0;
}
void GraphEditor::dropNode(int id){
    beforeEdit();
    if(data.remove(id)){selected=0;changed();}
    finishEdit();cancelMotion();
}
void GraphEditor::duplicate(int id){
    beforeEdit();
    if(auto next=data.duplicate(id)){selected=next;changed(false);}
    finishEdit();cancelMotion();
}
void GraphEditor::change(Graph&& g,std::string name,ProjectManager& project){
    data=std::move(g);file=std::move(name);saved=data.serialize();modified=false;
    stamp=file.empty()?fs::file_time_type{}:modifiedAt(location(project,file));
    undoList.clear();redoList.clear();cancelMotion();finishEdit();
    fit=initialized=update=true;selected=0;valid=false;
    info.clear();lastError.clear();generated.clear();
}
void GraphEditor::load(const std::string& name,ProjectManager& project,RenderSystem& renderer){
    if(name==":new" || name==":copy"){
        wantCreate=name==":new";wantSaveAs=!wantCreate;
        if(!fromMesh)preset=wantCreate?1:preset;
        auto base=fromMesh?newName:wantCreate?std::string(Graph::presetName(preset)):
            (file.empty()?newName:stem(file)+" copy");
        if(base.empty())base="Material";
        auto next=base;
        std::error_code ec;
        for(int i=2;i<1000 && fs::exists(fs::u8path(location(project,next+".fluxmat")),ec);++i)
            next=base+" "+std::to_string(i);
        std::snprintf(this->name,sizeof(this->name),"%s",next.c_str());
        dialogError.clear();return;
    }
    Graph next;
    std::string error;
    if(!Graph::validFile(name) || !next.load(location(project,name),error)){
        announce(error.empty()?"Invalid material name":error);return;
    }
    change(std::move(next),name,project);newName=stem(name);compile(renderer);
}
void GraphEditor::compile(RenderSystem& renderer){
    update=false;
    valid=renderer.previewGraph(data,lastError);
    if(valid){
        Graph::Code code;
        data.compile(code,lastError);animate=code.animated;
        generated=code.functions+"\n// Material evaluation\n"+code.body;
        previewDirty=true;
        renderer.setLiveMaterial(live?file:"");
        renderer.resetHistory();
    }
}
bool GraphEditor::storeAs(const std::string& next,bool overwrite,ProjectManager& project,RenderSystem& renderer){
    if(!Graph::validFile(next)){lastError="Enter a valid material name";return false;}
    if(update)compile(renderer);
    if(!valid)return false;
    auto path=location(project,next);
    if(overwrite && modifiedAt(path)!=stamp){
        lastError="Changed on disk. Save a copy or reopen the material";return false;
    }
    auto snapshot=data.serialize();
    if(!ProjectManager::saveText(path,snapshot,overwrite)){
        lastError=overwrite?"Cannot save this material":"File already exists or cannot be created";
        return false;
    }
    file=next;stamp=modifiedAt(path);saved=std::move(snapshot);modified=false;lastError.clear();
    renderer.invalidateMaterial(file);renderer.setLiveMaterial(live?file:"");renderer.resetHistory();
    announce("Saved "+stem(file));return true;
}
bool GraphEditor::save(ProjectManager& project,RenderSystem& renderer){
    if(file.empty())return storeAs((newName.empty()?std::string("Material"):newName)+".fluxmat",false,project,renderer);
    return storeAs(file,true,project,renderer);
}
void GraphEditor::assign(SceneObject* target,History& history){
    if(file.empty() || !assignable(target) || target->mesh.materialGraph==file)return;
    history.edit(History::Properties(*target));
    target->mesh.materialGraph=file;
    history.finish();announce("Assigned to "+target->name);
}


void GraphEditor::dialogs(RenderSystem& renderer,ProjectManager& project,SceneObject* object,History& history){
    if(!request.empty()){
        auto target=std::exchange(request,{});
        if(modified && target!=":copy"){
            afterConfirm=target;ImGui::OpenPopup("Unsaved material");
        }else load(target,project,renderer);
    }
    if(ImGui::BeginPopupModal("Unsaved material",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
        ImGui::Text("Save changes to %s?",file.empty()?newName.c_str():file.c_str());
        if(!lastError.empty())ImGui::TextColored(col(textErr),"%s",lastError.c_str());
        bool proceed=ImGui::Button("Save",{105,0}) && save(project,renderer);
        ImGui::SameLine();
        if(ImGui::Button("Discard",{105,0}))proceed=true;
        ImGui::SameLine();
        if(ImGui::Button("Cancel",{105,0}) || key(ImGuiKey_Escape)){
            fromMesh.reset();wantAssign=false;afterConfirm.clear();ImGui::CloseCurrentPopup();
        }
        if(proceed){
            auto next=std::exchange(afterConfirm,{});
            ImGui::CloseCurrentPopup();load(next,project,renderer);
        }
        ImGui::EndPopup();
    }
    if(wantCreate || wantSaveAs){
        if(!ImGui::IsPopupOpen("Material file"))ImGui::OpenPopup("Material file");
    }
    if(ImGui::BeginPopupModal("Material file",nullptr,ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoTitleBar)){
        ImGui::PushFont(nullptr,19);
        ImGui::TextUnformatted(wantCreate?"New material":"Save material as");
        ImGui::PopFont();ImGui::Spacing();
        ImGui::TextDisabled("Assets / Materials");
        ImGui::SetNextItemWidth(352);
        if(ImGui::IsWindowAppearing())ImGui::SetKeyboardFocusHere();
        bool enter=ImGui::InputTextWithHint("##material","File name",name,sizeof(name),
                                           ImGuiInputTextFlags_EnterReturnsTrue|ImGuiInputTextFlags_AutoSelectAll);
        if(wantCreate){
            ImGui::TextUnformatted("Start from");
            ImGui::SetNextItemWidth(352);
            if(ImGui::BeginCombo("##preset",fromMesh?"Selected mesh":Graph::presetName(preset))){
                for(int i=0;i<Graph::Presets;i++){
                    if(ImGui::Selectable(Graph::presetName(i),!fromMesh && preset==i)){
                        if(name==std::string(Graph::presetName(preset)))
                            std::snprintf(name,sizeof(name),"%s",Graph::presetName(i));
                        preset=i;fromMesh.reset();
                    }
                }
                ImGui::EndCombo();
            }
        }
        if(assignable(object)){
            std::string label="Assign to "+object->name;
            Studio::toggle(label.c_str(),&wantAssign);
        }else wantAssign=false;
        if(!dialogError.empty())ImGui::TextColored(col(textErr),"%s",dialogError.c_str());
        ImGui::Spacing();
        if(ImGui::Button(wantCreate?"Create":"Save",{172,0}) || enter){
            std::string next=name;
            if(fs::u8path(next).extension()!=".fluxmat")next+=".fluxmat";
            bool ok=false;
            if(!Graph::validFile(next))dialogError="Choose a valid file name";
            else if(wantCreate){
                Graph g=fromMesh?*fromMesh:Graph::example(preset);
                if(!renderer.previewGraph(g,dialogError))update=true;
                else if(!ProjectManager::saveText(location(project,next),g.serialize(),false)){
                    update=true;dialogError="A file with this name may already exist";
                }else{change(std::move(g),next,project);compile(renderer);ok=true;}
            }else{
                ok=storeAs(next,false,project,renderer);
                if(!ok)dialogError=lastError;
            }
            if(ok){
                if(wantAssign)assign(object,history);
                fromMesh.reset();wantAssign=wantSaveAs=wantCreate=false;
                ImGui::CloseCurrentPopup();
            }
        }
        ImGui::SameLine();
        if(ImGui::Button("Cancel",{-1,0}) || key(ImGuiKey_Escape)){
            fromMesh.reset();wantAssign=wantSaveAs=wantCreate=false;ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
    if(viewCode){
        ImGui::OpenPopup("Generated GLSL");viewCode=false;
    }
    if(ImGui::IsPopupOpen("Generated GLSL"))
        ImGui::SetNextWindowSize({std::min(880.f,ImGui::GetIO().DisplaySize.x*.84f),std::min(610.f,ImGui::GetIO().DisplaySize.y*.78f)},ImGuiCond_Appearing);
    bool showing=true;
    if(ImGui::BeginPopupModal("Generated GLSL",&showing)){
        if(ImGui::Button("Copy GLSL"))ImGui::SetClipboardText(generated.c_str());
        ImGui::SameLine();ImGui::TextDisabled("Inserted in space_surface.frag");
        ImGui::BeginChild("Source",{-1,0},0,ImGuiWindowFlags_HorizontalScrollbar);
        ImGui::TextUnformatted(generated.c_str());
        ImGui::EndChild();
        if(key(ImGuiKey_Escape))ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

void GraphEditor::picker(ProjectManager& project){
    if(!ImGui::BeginPopup("Add node"))return;
    if(ImGui::IsWindowAppearing()){filter[0]=0;ImGui::SetKeyboardFocusHere();}
    ImGui::SetNextItemWidth(223);
    ImGui::InputTextWithHint("##search","Find node",filter,sizeof(filter));
    bool added=false,found=false;
    for(auto g:{"Input","Texture","Color","Math"}){
        bool first=true;
        for(int i=1;i<int(K::Count);++i){
            auto& desc=Graph::describe(K(i));
            if(std::string_view(desc.group)!=g || (filter[0] && !ImStristr(desc.label,nullptr,filter,nullptr)))continue;
            if(first && !filter[0]){ImGui::SeparatorText(g);first=false;}
            bool pick=ImGui::Selectable(desc.label);
            if(pick || (!found && key(ImGuiKey_Enter))){
                beforeEdit();int id=data.add(K(i),contextAt);
                if(id){selected=id;changed(false);}else announce("Node limit reached");
                finishEdit();added=true;ImGui::CloseCurrentPopup();
            }
            found=true;
        }
    }
    if(!found)ImGui::TextDisabled("No matching nodes");
    if(added)focus=true;
    ImGui::EndPopup();
    (void)project;
}
void GraphEditor::preview(RenderSystem& renderer){
    auto start=ImGui::GetCursorScreenPos();
    auto size=ImGui::GetContentRegionAvail();
    auto* dl=ImGui::GetWindowDrawList();
    const float h=ImGui::GetFrameHeight();
    dl->AddLine(start,{start.x,start.y+size.y},Studio::stroke,1);
    ImGui::SetCursorScreenPos({start.x+16,start.y+12});
    ImGui::TextUnformatted("Preview");
    ImGui::SameLine(std::max(92.f,size.x-72));
    if(ImGui::SmallButton(cube?"Cube":"Sphere")){cube=!cube;previewDirty=true;}
    tip("Switch between sphere and cube");
    auto now=ImGui::GetTime();
    auto side=std::max(40.f,std::min(size.x-12,size.y-2*h-26));
    auto center=ImVec2(start.x+size.x*.5f,start.y+h+10+(size.y-2*h-20)*.5f);
    auto tl=ImVec2(std::round(center.x-side*.5f),std::round(center.y-side*.5f));
    ImGui::SetCursorScreenPos(tl);
    ImGui::InvisibleButton("Turntable",{side,side});
    if(ImGui::IsItemHovered())ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    if(ImGui::IsItemActive() && ImGui::GetIO().MouseDelta.x){
        rotation+=ImGui::GetIO().MouseDelta.x*.022f;previewDirty=true;
    }
    if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0)){rotation=.28f;previewDirty=true;}
    tip("Drag to rotate. Double-click to reset");
    if(valid && (previewDirty || ((animate || renderer.pendingAssets()) && now-previewTick>.033) || now-previewTick>1.0)){
        previewTexture=renderer.renderMaterialPreview(float(now),rotation,cube);
        previewDirty=false;previewTick=now;
    }
    if(previewTexture)dl->AddImage((ImTextureID)previewTexture,tl,{tl.x+side,tl.y+side},{0,1},{1,0});
    ImGui::SetCursorScreenPos({start.x+16,start.y+size.y-h-8});
    bool wasLive=live;
    ImGui::BeginDisabled(file.empty());
    Studio::toggle("Live in scene",&live);
    ImGui::EndDisabled();
    if(wasLive!=live){renderer.setLiveMaterial(live?file:"");renderer.resetHistory();}
}

void GraphEditor::drawOptions(Graph::Node& node,ProjectManager& project,V base,float z,float textHeight,bool interactive){
    auto* dl=ImGui::GetWindowDrawList();
    const auto& spec=node.spec();
    float fieldH=std::max(14.f,row*z-8*z);
    auto fieldBg=IM_COL32(23,24,28,255);
    ImGui::PushID(node.id);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding,4*z);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{5*z,std::max(0.f,(fieldH-ImGui::GetFontSize())*.5f)});
    ImGui::PushStyleColor(ImGuiCol_FrameBg,fieldBg);
    ImGui::PushStyleColor(ImGuiCol_FrameBgHovered,IM_COL32(47,49,56,255));
    for(int p=0;p<spec.count();p++){
        const auto& port=spec.inputs[p];
        float y=base.y+(header+6+row*(p+.5f))*z;
        bool linked=node.from[p]!=0,plain=port.type==Type::Color;
        auto& v=node.value[p];
        bool portOnly=!port.editable || (node.kind==K::Surface && p==4);
        if(z>.40f){
            dl->AddText({base.x+15*z,y-textHeight*.5f},linked?white:ink,port.label);
            if(portOnly && !linked && port.type==Type::Vector)
                dl->AddText({base.x+(width-34)*z,y-textHeight*.5f},muted,"UV");
        }
        if(linked || portOnly)continue;
        float x=base.x+(width-92)*z,w=80*z;
        if(!interactive || z<.57f){
            if(plain){
                dl->AddRectFilled({x,y-fieldH*.5f},{x+w,y+fieldH*.5f},ImGui::ColorConvertFloat4ToU32({v.x,v.y,v.z,1}),3*z);
            }else{
                char num[48];std::snprintf(num,sizeof(num),"%.3g",v.x);
                dl->AddText({x+4*z,y-textHeight*.5f},white,num);
            }
            continue;
        }
        auto old=v;
        ImGui::SetCursorScreenPos({x,y-fieldH*.5f});
        ImGui::PushID(p);ImGui::SetNextItemWidth(w);
        bool edit=false;
        if(plain){
            auto flags=ImGuiColorEditFlags_NoAlpha|ImGuiColorEditFlags_NoTooltip;
            if(ImGui::ColorButton("##swatch",{v.x,v.y,v.z,1},flags,{w,fieldH}))ImGui::OpenPopup("Color");
            if(ImGui::IsItemHovered()){
                ImGui::SetTooltip("Linear RGB   %.3f   %.3f   %.3f",v.x,v.y,v.z);
            }
            if(ImGui::BeginPopup("Color")){
                ImGui::SetNextItemWidth(234);
                edit=ImGui::ColorPicker3("##rgb",&v.x,ImGuiColorEditFlags_NoAlpha|
                   ImGuiColorEditFlags_DisplayHex|ImGuiColorEditFlags_DisplayRGB|ImGuiColorEditFlags_PickerHueWheel);
                ImGui::EndPopup();
            }
        }else if(node.kind==K::Channel && p==1){
            int index=std::clamp(int(v.x),0,2);
            edit=ImGui::Combo("##channel",&index,"R\0G\0B\0");
            if(edit)v=glm::vec3(index);
        }else{
            float scale=std::min(.06f,(port.maximum-port.minimum)*.004f);
            edit=ImGui::DragFloat("##value",&v.x,scale,port.minimum,port.maximum,"%.3f",ImGuiSliderFlags_AlwaysClamp);
            if(edit)v=glm::vec3(v.x);
            tip("Drag or Ctrl+click to type");
        }
        if(edit){
            if(!movePreview){
                auto save=v;v=old;beforeEdit();v=save;
            }
            movePreview=true;changed();
        }
        ImGui::PopID();
    }
    if(node.kind==K::Ramp){
        auto a=base+P(16,height(node)-19)*z;
        auto b=a+P(width-28,10)*z;
        auto shade=[](auto value){return ImGui::ColorConvertFloat4ToU32({value.x,value.y,value.z,1});};
        auto lo=shade(node.value[1]),hi=shade(node.value[2]);
        float t=std::clamp(node.value[3].x,0.f,.99f),u=std::clamp(node.value[4].x,t+.01f,1.f);
        float x=glm::mix(a.x,b.x,t),y=glm::mix(a.x,b.x,u);
        dl->AddRectFilled(xy(a),{x,b.y},lo,0);
        dl->AddRectFilledMultiColor({x,a.y},{y,b.y},lo,hi,hi,lo);
        dl->AddRectFilled({y,a.y},xy(b),hi,0);
    }
    if(node.kind==K::Image && interactive && z>.55f){
        auto a=base+P(14,height(node)-row-5)*z;
        ImGui::SetCursorScreenPos(xy(a));ImGui::SetNextItemWidth((width-26)*z);
        if(ImGui::BeginCombo("##texture",node.texture.empty()?"Select texture":node.texture.c_str())){
            if(ImGui::Selectable("None",node.texture.empty())){
                beforeEdit();node.texture.clear();changed();
            }
            for(auto& f:project.listAssets("Textures")){
                if(ImGui::Selectable(f.c_str(),node.texture==f)){
                    beforeEdit();node.texture=f;changed();
                }
            }
            ImGui::EndCombo();
        }
        if(ImGui::BeginDragDropTarget()){
            if(auto* payload=ImGui::AcceptDragDropPayload("FLUX_ASSET_TEX")){
                auto path=fs::u8path(static_cast<const char*>(payload->Data));
                if(path.parent_path().lexically_normal()==fs::u8path(project.getTexturesDir()).lexically_normal()){
                    beforeEdit();node.texture=path.filename().u8string();changed();
                }else announce("Import this image into Assets / Textures first");
            }
            ImGui::EndDragDropTarget();
        }
    }
    ImGui::PopStyleColor(2);ImGui::PopStyleVar(2);ImGui::PopID();
}
void GraphEditor::canvas(ProjectManager& project,ImFont* semibold,bool add){
    auto* dl=ImGui::GetWindowDrawList();
    auto& io=ImGui::GetIO();
    const auto box=ImGui::GetCurrentWindow()->InnerRect;
    V first=pos(box.Min),last=pos(box.Max),size=last-first;
    if(size.x<20 || size.y<20 || data.nodes.empty())return;
    if(!ImGui::IsMouseDown(0) && !ImGui::IsAnyItemActive())movePreview=false;
    const auto mouse=pos(io.MousePos);
    bool hover=ImGui::IsWindowHovered() && box.Contains(io.MousePos);
    bool keys=ImGui::IsWindowFocused() && !io.WantTextInput && !ImGui::IsAnyItemActive();
    if(canvasSize!=size){
        if(autoFit)fit=true;
        else pan+=(size-canvasSize)*.5f;
        canvasSize=size;
    }
    if(hover && (ImGui::IsMouseClicked(0) || ImGui::IsMouseClicked(1) || ImGui::IsMouseClicked(2)))ImGui::SetWindowFocus();
    if((keys && key(ImGuiKey_F)) || fit){
        V low(1e7f),high(-1e7f);
        for(auto& n:data.nodes){
            low=glm::min(low,n.pos);high=glm::max(high,n.pos+P(width,height(n)));
        }
        auto bounds=high-low;
        zoom=std::clamp(std::min((size.x-64)/bounds.x,(size.y-40)/bounds.y),.36f,1.15f);
        autoFit=true;
        pan=(size-(high+low)*zoom)*.5f;fit=false;
    }
    if(hover && io.MouseWheel && !dragging){
        autoFit=false;
        auto anchor=(mouse-first-pan)/zoom;
        zoom=std::clamp(zoom*std::pow(1.13f,io.MouseWheel),.36f,1.9f);
        pan=mouse-first-anchor*zoom;
    }
    if(hover && (ImGui::IsMouseClicked(2) || (ImGui::IsKeyDown(ImGuiKey_Space) && ImGui::IsMouseClicked(0))))panning=true;
    if(panning && !ImGui::IsMouseDown(2) && !ImGui::IsMouseDown(0))panning=false;
    if(panning){autoFit=false;pan+=pos(io.MouseDelta);ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);}
    auto screen=[&](P p){return first+pan+p*zoom;};
    const auto local=(mouse-first-pan)/zoom;
    auto& nodes=data.nodes;
    int hoverId=0,portNode=0,socket=-1;
    bool headerHit=false;
    bool dialog=ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel);
    if(hover && !panning && !dialog){
        for(int pass=0;pass<2 && !hoverId;++pass){
            for(auto it=nodes.rbegin();it!=nodes.rend();++it){
                if((it->id==selected)!=(pass==0))continue;
                auto& n=*it;
                const auto& spec=n.spec();
                for(int p=-1;p<spec.count();p++){
                    if((p<0 && spec.result==Type::None) || (p>=0 && !spec.inputs[p].linkable))continue;
                    if(near(screen(portPos(n,p)),mouse,std::max(8.f,10*zoom))){
                        portNode=n.id;socket=p;hoverId=n.id;break;
                    }
                }
                auto offset=local-n.pos;
                if(offset.x>=0 && offset.x<=width && offset.y>=0 && offset.y<=height(n)){
                    hoverId=n.id;headerHit=offset.y<=header;
                }
                if(hoverId)break;
            }
        }
        if(portNode)ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        if(ImGui::IsMouseClicked(0)){
            selected=hoverId;
            if(portNode){
                auto& n=*data.get(portNode);
                if(socket>=0 && io.KeyAlt && n.from[socket]){
                    beforeEdit();n.from[socket]=0;changed();
                }else{wireNode=portNode;wirePort=socket;}
            }else if(headerHit){
                dragging=true;dragDelta=data.get(hoverId)->pos-local;
                beforeEdit();
            }
        }
        if(ImGui::IsMouseClicked(1)){
            if(wireNode){wireNode=0;}
            else if(portNode && socket>=0 && data.get(portNode)->from[socket]){
                beforeEdit();data.get(portNode)->from[socket]=0;changed();
            }else if(hoverId){
                contextNode=selected=hoverId;ImGui::OpenPopup("Node options");
            }else add=true;
        }
    }
    if(dragging && selected && data.get(selected)){
        if(ImGui::IsMouseDown(0)){
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
            auto& target=*data.get(selected);
            auto next=glm::clamp(local+dragDelta,V(-1.e6f),V(1.e6f));
            if(io.KeyShift)next=glm::round(next/16.f)*16.f;
            if(glm::length(target.pos-next)>.05f){target.pos=next;changed(false);}
        }else{dragging=false;finishEdit();}
    }
    if(wireNode && !ImGui::IsMouseDown(0)){
        if(portNode && (wirePort<0)!=(socket<0)){
            int a=wirePort<0?wireNode:portNode,b=wirePort<0?portNode:wireNode,p=wirePort<0?socket:wirePort;
            if(data.get(b)->from[p]!=a){
                beforeEdit();std::string note;
                if(data.connect(a,b,p,note))changed();
                else announce(note);
                finishEdit();
            }
        }else if(portNode)announce("Connect an output to an input");
        wireNode=0;
    }
    if(keys && !dialog){
        if(key(ImGuiKey_Escape)){cancelMotion();finishEdit();selected=0;}
        if(key(ImGuiKey_Delete) && selected)dropNode(selected);
        if(io.KeyCtrl && key(ImGuiKey_D) && selected)duplicate(selected);
        if(key(ImGuiKey_Tab) || (io.KeyShift && key(ImGuiKey_A)))add=true;
    }
    if(add){
        contextAt=(hover?local:((size*.5f-pan)/zoom))-P(24,16);
        ImGui::OpenPopup("Add node");
    }
    picker(project);
    if(ImGui::BeginPopup("Node options")){
        if(auto* n=data.get(contextNode)){
            ImGui::TextDisabled("%s",n->spec().label);
            ImGui::Separator();
            bool can=n->kind!=K::Surface;
            if(ImGui::MenuItem("Disconnect inputs")){beforeEdit();n->from.fill(0);changed();}
            if(ImGui::MenuItem("Duplicate","Ctrl+D",false,can))duplicate(contextNode);
            if(ImGui::MenuItem("Delete","Del",false,can))dropNode(contextNode);
        }
        ImGui::EndPopup();
    }

    dl->PushClipRect(box.Min,box.Max,true);
    const float z=zoom;
    const float spacing=(z<.7f?48.f:24.f)*z;
    for(float y=first.y+std::fmod(pan.y,spacing);y<last.y;y+=spacing)
        for(float x=first.x+std::fmod(pan.x,spacing);x<last.x;x+=spacing)
            dl->AddCircleFilled({std::round(x),std::round(y)},1,IM_COL32(45,46,52,255),4);
    for(auto& n:nodes){
        for(int p=0;p<n.spec().count();p++)if(auto* source=data.get(n.from[p])){
            auto tint=signal(source->spec().result);
            bool on=n.id==selected || source->id==selected || (portNode==n.id && p==socket);
            cable(dl,screen(portPos(*source,-1)),screen(portPos(n,p)),(tint&0x00ffffff)|
                  (on?0xff000000:0xbe000000),on?2.45f:1.75f);
        }
    }
    if(auto* source=data.get(wireNode)){
        V fixed=screen(portPos(*source,wirePort));
        if(wirePort<0)cable(dl,fixed,mouse,signal(source->spec().result),2.5f);
        else cable(dl,mouse,fixed,signal(source->spec().inputs[wirePort].type),2.5f);
    }
    const float font=std::max(z>=.55f?12.f:9.f,std::round(15.f*z));
    for(int pass=0;pass<2;pass++)for(auto& n:nodes){
        bool active=n.id==selected;
        if(active!=(pass!=0))continue;
        auto& spec=n.spec();
        auto a=screen(n.pos),b=screen(n.pos+P(width,height(n)));
        if(b.x+12<first.x || b.y<first.y || a.x-12>last.x || a.y>last.y)continue;
        bool output=n.kind==K::Surface;
        float round=7*z;
        dl->AddRectFilled(xy(a+P(0,4)),xy(b+P(0,4)),IM_COL32(0,0,0,64),round);
        dl->AddRectFilled(xy(a),xy(b),IM_COL32(35,36,41,255),round);
        dl->AddRectFilled(xy(a),{b.x,a.y+header*z},output?IM_COL32(42,57,70,255):IM_COL32(45,46,52,255),
                          round,spec.count()?ImDrawFlags_RoundCornersTop:ImDrawFlags_RoundCornersAll);
        dl->AddRect(xy(a),xy(b),active?accent:n.id==hoverId?muted:edge,round,0,active?1.8f:1.f);
        ImGui::PushFont(semibold,font);
        float yy=a.y+header*.5f*z;
        dl->AddText({a.x+14*z,yy-ImGui::GetFontSize()*.5f},output?accent:white,spec.label);
        ImGui::PopFont();
        ImGui::PushFont(nullptr,font);
        if(n.kind==K::Noise || n.kind==K::Stripes || n.kind==K::Sine || n.kind==K::Time){
            auto point=[&](int i){
                float s=n.kind==K::Noise?std::sin(i*.67f)*.7f+std::sin(i*1.35f)*.27f+std::sin(i*2.6f)*.23f:
                    n.kind==K::Time?float(i)/14-1:std::sin(i*.39f);
                return ImVec2(b.x-(52-i)*z,yy+5*z*s);
            };
            for(int i=1;i<=29;i++)dl->AddLine(point(i-1),point(i),muted,1.3f);
        }
        drawOptions(n,project,a,z,ImGui::GetFontSize(),(!hoverId || n.id==hoverId || ImGui::IsAnyItemActive()) && !wireNode && !panning);
        ImGui::PopFont();
        for(int p=-1;p<spec.count();p++){
            if((p<0 && output) || (p>=0 && !spec.inputs[p].linkable))continue;
            auto at=screen(portPos(n,p));
            bool hot=portNode==n.id && p==socket;
            float radius=std::clamp(5.f*z,3.8f,7.0f)+(hot?1.8f:0.f);
            auto type=p<0?spec.result:spec.inputs[p].type;
            auto tint=hot?white:signal(type);
            dl->AddCircleFilled(xy(at),radius+2,IM_COL32(21,21,24,255),20);
            dl->AddCircleFilled(xy(at),radius,tint,20);
            if(p>=0 && !n.from[p])dl->AddCircleFilled(xy(at),radius*.59f,IM_COL32(33,34,38,255),20);
            if(hot && !wireNode){
                const char* typeName=type==Type::Value?"Scalar":type==Type::Color?"Color":type==Type::Any?"Value or RGB":"Vector";
                ImGui::SetTooltip("%s %s%s",typeName,p<0?"output":"input",p>=0 && n.from[p]?"   Right-click to disconnect":"");
            }
        }
    }
    if(!lastError.empty() || (noticeUntil>ImGui::GetTime() && !info.empty())){
        auto message=lastError.empty()?info:lastError;
        auto line=message.substr(0,message.find('\n'));
        auto at=first+P(12,10);
        auto bounds=at+pos(ImGui::CalcTextSize(line.c_str()))+P(20,12);
        dl->AddRectFilled(xy(at),xy(bounds),IM_COL32(33,35,40,251),5);
        dl->AddText(xy(at+P(10,6)),lastError.empty()?white:textErr,line.c_str());
        if(lastError.size() && ImGui::IsMouseHoveringRect(xy(at),xy(bounds)))ImGui::SetTooltip("%s",lastError.c_str());
    }
    dl->PopClipRect();
    ImGui::SetCursorScreenPos(xy(first));
    ImGui::Dummy({1,1});
}

void GraphEditor::show(RenderSystem& renderer,ProjectManager& project,SceneObject* object,History& history,ImFont* font){
    if(!initialized){
        newName=Graph::presetName(1);
        change(Graph::example(1),{},project);
        if(request.empty() && object && !object->mesh.materialGraph.empty())request=object->mesh.materialGraph;
    }
    // The dock can become visible before scene selection is restored. In that case
    // follow the first assigned graph only while the starter draft is untouched.
    if(file.empty() && !modified && request.empty() && object && !object->mesh.materialGraph.empty() &&
        !wantCreate && !wantSaveAs && !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel) &&
        fs::is_regular_file(fs::u8path(location(project,object->mesh.materialGraph))) && info.empty())
        request=object->mesh.materialGraph;
    if(update)compile(renderer);
    auto& io=ImGui::GetIO();
    focus=ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);
    const bool ctrl=focus && io.KeyCtrl && !io.WantTextInput &&
        !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel);
    if(ctrl && key(ImGuiKey_Z))undo(io.KeyShift);
    if(ctrl && key(ImGuiKey_Y))undo(true);
    auto w=ImGui::GetContentRegionAvail().x;
    float scale=ImGui::GetFontSize()/15.f;
    float fw=std::clamp(w*.22f,100.f,236.f*scale);
    ImGui::SetNextItemWidth(fw);
    auto title=file.empty()?newName+"  (draft)":stem(file);
    if(modified)title+=" *";
    if(ImGui::BeginCombo("##asset",title.c_str())){
        if(ImGui::Selectable("New material...")){request=":new";wantAssign=false;}
        ImGui::Separator();
        auto list=project.listAssets("Materials");
        if(list.empty())ImGui::TextDisabled("No saved materials");
        for(auto& f:list)if(Graph::validFile(f) && ImGui::Selectable(stem(f).c_str(),file==f))request=f;
        ImGui::EndCombo();
    }
    if(!file.empty() && ImGui::BeginDragDropSource()){
        ImGui::SetDragDropPayload("FLUX_MATERIAL",file.c_str(),file.size()+1);
        ImGui::TextUnformatted(title.c_str());ImGui::EndDragDropSource();
    }
    ImGui::SameLine();
    if(w>650*scale){
        if(ImGui::Button("New")){request=":new";wantAssign=false;}
        ImGui::SameLine();
    }
    if(ImGui::Button("Save") || (ctrl && key(ImGuiKey_S))){
        if(io.KeyShift || file.empty()){request=":copy";wantAssign=false;}
        else save(project,renderer);
    }
    tip("Save this material   Ctrl+S");
    ImGui::SameLine();
    if(ImGui::Button("..."))ImGui::OpenPopup("Graph options");
    if(ImGui::BeginPopup("Graph options")){
        if(ImGui::MenuItem("Save as","Ctrl+Shift+S")){request=":copy";wantAssign=false;}
        if(ImGui::MenuItem("Reopen from disk",nullptr,false,!file.empty()))request=file;
        if(ImGui::MenuItem("Show GLSL",nullptr,false,valid))viewCode=true;
        ImGui::Separator();
        if(ImGui::MenuItem("Undo","Ctrl+Z",false,!undoList.empty()))undo(false);
        if(ImGui::MenuItem("Redo","Ctrl+Y",false,!redoList.empty()))undo(true);
        if(ImGui::MenuItem("Frame graph","F"))fit=true;
        if(ImGui::MenuItem("Show preview",nullptr,&showPreview))fit=true;
        ImGui::EndPopup();
    }
    ImGui::SameLine(0,16);
    bool add=ImGui::Button("+ Add node");
    tip("Right-click on the canvas or press Tab");
    if(w>595*scale){
        ImGui::SameLine();
        if(ImGui::Button("Frame"))fit=true;
        tip("Frame all nodes   F");
    }
    if(w>810*scale){
        ImGui::SameLine();
        ImGui::TextDisabled("%.0f%%",zoom*100);
        tip("Wheel to zoom. Middle mouse or Space + drag to pan");
    }
    if(w>470*scale){
        auto remaining=ImGui::GetContentRegionAvail().x+ImGui::GetWindowPos().x+ImGui::GetCursorPosX()-ImGui::GetItemRectMax().x;
        auto button=(assignable(object) && remaining>235*scale)?std::string("Assign to ")+object->name:"Assign";
        bool same=assignable(object) && !file.empty() && file==object->mesh.materialGraph;
        if(same)button="Assigned";
        float buttonW=std::min(205*scale,ImGui::CalcTextSize(button.c_str()).x+24);
        if(remaining>buttonW+8){
            ImGui::SameLine(ImGui::GetCursorPosX()+w-buttonW);
            ImGui::BeginDisabled(!assignable(object) || same || !valid);
            if(ImGui::Button(button.c_str(),{buttonW,0})){
                if(file.empty()){request=":copy";wantAssign=true;}
                else assign(object,history);
            }
            ImGui::EndDisabled();
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("%s",!assignable(object)?"Select an opaque mesh in the scene":object->name.c_str());
        }
    }
    dialogs(renderer,project,object,history);
    auto avail=ImGui::GetContentRegionAvail();
    bool side=showPreview && avail.x>=646.f*scale && avail.y>148.f;
    float pane=side?std::clamp(avail.x*.208f,180.f,288.f):0.f;
    constexpr auto flags=ImGuiWindowFlags_NoScrollWithMouse|ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoNavInputs;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{0,0});
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding,4);
    ImGui::PushStyleColor(ImGuiCol_ChildBg,canvasBg);
    if(ImGui::BeginChild("Node canvas",{std::max(20.f,avail.x-pane),0},0,flags))canvas(project,font,add);
    ImGui::EndChild();
    ImGui::PopStyleColor();
    if(update)compile(renderer);
    if(side){
        ImGui::SameLine(0,0);
        ImGui::PushStyleColor(ImGuiCol_ChildBg,IM_COL32(29,30,34,255));
        if(ImGui::BeginChild("Preview",{-1,0},0,flags))preview(renderer);
        ImGui::EndChild();ImGui::PopStyleColor();
    }
    ImGui::PopStyleVar(2);
}
} // namespace Flux
