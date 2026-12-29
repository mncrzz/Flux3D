#include "renderer/MaterialGraph.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <locale>
#include <sstream>
#include <unordered_map>
#include <limits>
#include <utility>
namespace fs=std::filesystem;
namespace Flux {
namespace {
using MG=MaterialGraph;
using Kind=MG::Kind;
using Type=MG::Type;
using Port=MG::Port;
using V=glm::vec3;
Port f(const char* label,float value=0,float low=0,float high=1,bool link=true){
    return {label,Type::Value,V(value),low,high,true,link};
}
Port c(const char* label,V rgb,bool link=true){return {label,Type::Color,rgb,0,1,true,link};}
Port op(const char* label,float value=0){return {label,Type::Any,V(value),-64,64};}
const Port coord={"Vector",Type::Vector,V(0),0,1,false,true};
const MG::Spec registry[]={
    {"surface","PBR surface","Output",Type::None,{c("Base color",{.45f,.5f,.56f}),f("Roughness",.38f,.04f),f("Metallic"),c("Emission",V(0)),f("Height",0,-1,1)}},
    {"color","Color","Input",Type::Color,{c("Color",{.12f,.33f,.54f},false)}},
    {"number","Value","Input",Type::Value,{f("Value",.5f,-64,64,false)}},
    {"uv","UV","Input",Type::Vector,{}},
    {"object","Object position","Input",Type::Vector,{}},
    {"world","World position","Input",Type::Vector,{}},
    {"normal","Normal","Input",Type::Vector,{}},
    {"time","Time","Input",Type::Value,{f("Speed",1,-12,12)}},
    {"albedo","Base map","Input",Type::Color,{coord}},
    {"image","Image","Texture",Type::Color,{coord}},
    {"tile","UV transform","Texture",Type::Vector,{coord,f("Scale",1,.001f,128),f("Rotate",0,-360,360),f("Offset X",0,-10,10),f("Offset Y",0,-10,10)}},
    {"noise","Fractal noise","Texture",Type::Value,{coord,f("Scale",5,.01f,256),f("Detail",.55f,0,.92f),f("Seed",0,0,128)}},
    {"cells","Voronoi","Texture",Type::Value,{coord,f("Scale",8,.01f,128),f("Jitter",.9f)}},
    {"checker","Checker","Texture",Type::Value,{coord,f("Scale",8,.01f,128)}},
    {"stripes","Wave","Texture",Type::Value,{coord,f("Scale",6,.01f,256),f("Phase",0,-100,100),f("Distortion",.25f,0,12)}},
    {"fresnel","Fresnel","Input",Type::Value,{f("Power",3,.01f,32),f("Bias",0)}},
    {"sine","Sine","Math",Type::Value,{f("Phase",0,-32,32)}},
    {"add","Add","Math",Type::Any,{op("A"),op("B")}},
    {"sub","Subtract","Math",Type::Any,{op("A"),op("B")}},
    {"mul","Multiply","Math",Type::Any,{op("A",1),op("B",.5f)}},
    {"div","Divide","Math",Type::Any,{op("A",1),op("B",2)}},
    {"pow","Power","Math",Type::Any,{op("Base",.5f),f("Power",2,.001f,12)}},
    {"blend","Mix","Color",Type::Color,{c("A",{.028f,.073f,.105f}),c("B",{.48f,.65f,.67f}),f("Factor",.5f)}},
    {"ramp","Color ramp","Color",Type::Color,{f("Factor",.5f),c("Low",{.035f,.055f,.09f}),c("High",{.74f,.85f,.95f}),f("Start",.25f),f("End",.75f)}},
    {"invert","Invert","Color",Type::Any,{op("Input",.5f)}},
    {"clamp","Clamp","Math",Type::Any,{op("Input",.5f),f("Min",0,-16,16),f("Max",1,-16,16)}},
    {"dot","Dot product","Math",Type::Value,{op("A"),op("B",1)}},
    {"channel","Channel","Color",Type::Value,{c("RGB",V(.5f)),f("Channel",0,0,2,false)}}
};
static_assert(sizeof(registry)/sizeof(*registry)==int(Kind::Count));
bool leaf(const std::string& value){
    if(value.empty() || value.size()>480 || value.find_first_of("\\/:<>?*\"|")!=value.npos ||
       value=="." || value==".." || value.back()=='.' || value.back()==' ')return false;
    return std::none_of(value.begin(),value.end(),[](unsigned char ch){return ch<32;});
}
bool fail(std::string& error,const std::string& message){error=message;return false;}
}
const MaterialGraph::Spec& MaterialGraph::describe(Kind k){return registry[int(k)];}
bool MaterialGraph::validFile(const std::string& file){
    return leaf(file) && file.size()>8 && file.compare(file.size()-8,8,".fluxmat")==0;
}
const MaterialGraph::Node* MaterialGraph::get(int id)const{
    for(auto& n:nodes)if(n.id==id)return &n;
    return nullptr;
}
MaterialGraph::Node* MaterialGraph::get(int id){
    return const_cast<Node*>(static_cast<const MaterialGraph&>(*this).get(id));
}
int MaterialGraph::add(Kind k,glm::vec2 pos){
    if(nodes.size()>=MaxNodes || int(k)<0 || k>=Kind::Count)return 0;
    int id=1;
    for(auto& n:nodes){
        if(k==Kind::Surface && n.kind==k)return 0;
        id=std::max(n.id+1,id);
    }
    if(id>1000000){id=1;while(get(id))++id;}
    Node n;n.id=id;n.kind=k;n.pos=pos;
    for(int i=0;i<Ports;++i)n.value[i]=n.spec().inputs[i].initial;
    nodes.emplace_back(std::move(n));
    return id;
}
int MaterialGraph::duplicate(int id){
    const Node* n=get(id);
    if(!n || n->kind==Kind::Surface)return 0;
    Node copy=*n;
    auto newId=add(copy.kind,copy.pos);
    if(!newId)return 0;
    copy.id=newId;copy.pos+=glm::vec2(24,40);
    nodes.back()=std::move(copy);
    return newId;
}
bool MaterialGraph::remove(int id){
    auto it=std::find_if(nodes.begin(),nodes.end(),[&](auto& n){return n.id==id;});
    if(it==nodes.end() || it->kind==Kind::Surface)return false;
    nodes.erase(it);
    for(auto& n:nodes)for(auto& input:n.from)if(input==id)input=0;
    return true;
}
bool MaterialGraph::connect(int source,int target,int port,std::string& error){
    auto* to=get(target);
    if(!to || port<0 || port>=to->spec().count() || !to->spec().inputs[port].linkable)
        return fail(error,"Choose an input socket");
    int old=std::exchange(to->from[port],source);
    if(validate(error))return true;
    to->from[port]=old;
    return false;
}
bool MaterialGraph::validate(std::string& error)const{
    error.clear();
    if(nodes.empty() || nodes.size()>MaxNodes)return fail(error,"Expected 1 to 96 nodes");
    std::unordered_map<int,int> ids;
    int outputs=0;
    for(int j=0;j<int(nodes.size());++j){
        auto& n=nodes[j];
        if(n.id<=0 || n.id>1000000 || !ids.emplace(n.id,j).second)return fail(error,"Invalid node ID");
        if(int(n.kind)<0 || n.kind>=Kind::Count)return fail(error,"Unknown node");
        if(n.kind==Kind::Surface)++outputs;
        if(!n.texture.empty() && (n.kind!=Kind::Image || !leaf(n.texture)))return fail(error,"Invalid texture name");
        if(!(std::abs(n.pos.x)<=1e6f && std::abs(n.pos.y)<=1e6f))return fail(error,"Invalid node position");
        for(int p=0;p<Ports;++p){
            auto& in=n.spec().inputs[p];
            if(n.from[p] && (!in.label || !in.linkable))return fail(error,"No socket on this input");
            for(int i=0;i<3;i++)if(!(std::abs(n.value[p][i])<=1.e5f))return fail(error,"Invalid node value");
        }
    }
    if(outputs!=1)return fail(error,"A graph needs one PBR surface");
    std::vector<unsigned char> mark(nodes.size());
    std::function<bool(int)> visit=[&](int i){
        if(mark[i]==1)return fail(error,"This wire would create a loop");
        if(mark[i]==2)return true;
        mark[i]=1;
        auto& n=nodes[i];
        for(int p=0;p<n.spec().count();++p){
            int src=n.from[p];
            if(!src)continue;
            auto at=ids.find(src);
            if(at==ids.end())return fail(error,"Missing source node");
            auto type=nodes[at->second].spec().result;
            if(type==Type::None)return fail(error,"A surface has no output socket");
            if(n.spec().inputs[p].type==Type::Vector && type!=Type::Vector && type!=Type::Any)
                return fail(error,"Use UV or a position vector here");
            if(!visit(at->second))return false;
        }
        mark[i]=2;return true;
    };
    for(int i=0;i<int(nodes.size());++i)if(!visit(i))return false;
    return true;
}

std::string MaterialGraph::serialize()const{
    std::ostringstream s;
    s.imbue(std::locale::classic());
    s<<std::setprecision(std::numeric_limits<float>::max_digits10);
    s<<"fluxmat 1 "<<nodes.size()<<'\n';
    for(auto& n:nodes){
        s<<n.id<<' '<<n.spec().key<<' '<<n.pos.x<<' '<<n.pos.y<<' '<<std::quoted(n.texture);
        for(int p=0;p<n.spec().count();++p){
            auto v=n.value[p];
            s<<"  "<<n.from[p]<<' '<<v.x<<' '<<v.y<<' '<<v.z;
        }
        s<<'\n';
    }
    return s.str();
}
bool MaterialGraph::parse(const std::string& text,std::string& error){
    if(text.size()>524288)return fail(error,"Graph file is too large");
    std::istringstream s(text);
    s.imbue(std::locale::classic());
    std::string token;
    int version=0,count=0;
    if(!(s>>token>>version>>count) || token!="fluxmat" || version!=1 || count<1 || count>MaxNodes)
        return fail(error,"Unsupported material format");
    MaterialGraph parsed;
    for(int i=0;i<count;++i){
        Node n;
        if(!(s>>n.id>>token>>n.pos.x>>n.pos.y>>std::quoted(n.texture)))return fail(error,"Incomplete node");
        auto spec=std::find_if(std::begin(registry),std::end(registry),[&](const auto& t){return t.key==token;});
        if(spec==std::end(registry))return fail(error,"Unknown node "+token);
        n.kind=Kind(spec-std::begin(registry));
        for(int p=0;p<spec->count();++p){
            auto& v=n.value[p];
            if(!(s>>n.from[p]>>v.x>>v.y>>v.z))return fail(error,"Incomplete input on "+token);
        }
        parsed.nodes.emplace_back(std::move(n));
    }
    if(s>>token)return fail(error,"Unexpected trailing data");
    if(!parsed.validate(error))return false;
    nodes.swap(parsed.nodes);
    return true;
}
bool MaterialGraph::load(const std::string& path,std::string& error){
    std::ifstream in(fs::u8path(path),std::ios::binary|std::ios::ate);
    if(!in || in.tellg()<0 || in.tellg()>524288)return fail(error,"Cannot read "+path);
    std::string data(static_cast<size_t>(in.tellg()),0);
    in.seekg(0);
    if(!in.read(data.data(),static_cast<std::streamsize>(data.size())))return fail(error,"Read failed");
    return parse(data,error);
}
const char* MaterialGraph::presetName(int i){
    static constexpr const char* names[]={"Solid","Patinated copper","Glazed ceramic","Veined stone","Signal pulse","Floor tiles"};
    return names[std::clamp(i,0,Presets-1)];
}
MaterialGraph MaterialGraph::plain(V color,float rough,float metal,V glow){
    MaterialGraph g;
    int id=g.add(Kind::Surface,{310,8});
    int base=g.add(Kind::Color,{24,8});
    auto* out=g.get(id);
    out->value[1]=V(rough);out->value[2]=V(metal);out->value[3]=glow;
    out->from[0]=base;g.get(base)->value[0]=color;
    return g;
}
MaterialGraph MaterialGraph::example(int i){
    if(i<=0 || i>=Presets)return plain({.065f,.21f,.31f},.33f,.2f,V(0));
    MaterialGraph g;
    g.nodes.reserve(16);
    auto make=[&](Kind kind,int x,int y)->Node&{
        int id=g.add(kind,glm::vec2(float(x),float(y)));return *g.get(id);
    };
    Node& surface=make(Kind::Surface,760,24);
    if(i==1){
        auto& pos=make(Kind::Object,0,24);
        auto& noise=make(Kind::Noise,236,24);noise.from[0]=pos.id;
        noise.value[1]=V(3.75f);noise.value[2]=V(.66f);
        auto& ramp=make(Kind::Ramp,496,24);ramp.from[0]=noise.id;
        ramp.value[1]={.64f,.226f,.076f};ramp.value[2]={.026f,.278f,.212f};
        ramp.value[3]=V(.445f);ramp.value[4]=V(.55f);
        auto& bump=make(Kind::Multiply,496,260);bump.from[0]=noise.id;bump.value[1]=V(.009f);
        surface.from={ramp.id,noise.id,0,0,bump.id};surface.value[2]=V(.69f);
    }else if(i==2){
        auto& rim=make(Kind::Fresnel,242,24);rim.value[0]=V(2.2f);
        auto& glaze=make(Kind::Blend,496,24);glaze.from[2]=rim.id;
        glaze.value[0]={.014f,.054f,.112f};glaze.value[1]={.17f,.61f,.72f};
        auto& speck=make(Kind::Noise,242,184);speck.value[1]=V(92);
        auto& rough=make(Kind::Multiply,496,200);rough.from[0]=speck.id;rough.value[1]=V(.4f);
        surface.from={glaze.id,rough.id};surface.value[2]=V(.16f);
    }else if(i==3){
        auto& obj=make(Kind::Object,0,24);
        auto& wave=make(Kind::Stripes,240,24);wave.from[0]=obj.id;
        wave.value[1]=V(1.7f);wave.value[3]=V(5.3f);
        auto& stone=make(Kind::Ramp,496,24);stone.from[0]=wave.id;
        stone.value[1]={.63f,.58f,.52f};stone.value[2]={.086f,.056f,.04f};
        stone.value[3]=V(.88f);stone.value[4]=V(1);
        surface.from[0]=stone.id;surface.value[1]=V(.22f);
    }else if(i==4){
        auto& time=make(Kind::Time,0,24);time.value[0]=V(1.5f);
        auto& pulse=make(Kind::Sine,241,24);pulse.from[0]=time.id;
        auto& intensity=make(Kind::Multiply,241,167);intensity.from[0]=pulse.id;intensity.value[1]=V(3);
        auto& tint=make(Kind::Color,240,313);tint.value[0]={.015f,.37f,.92f};
        auto& light=make(Kind::Multiply,496,164);light.from={tint.id,intensity.id};
        surface.value[0]={.032f,.045f,.058f};surface.value[2]=V(.67f);surface.from[3]=light.id;
    }else{
        auto& uv=make(Kind::UV,0,24);
        auto& checks=make(Kind::Checker,236,24);checks.from[0]=uv.id;
        auto& mix=make(Kind::Blend,496,24);mix.from[2]=checks.id;
        auto& rough=make(Kind::Noise,236,164);rough.from[0]=uv.id;rough.value[1]=V(59);
        surface.from={mix.id,rough.id};surface.value[2]=V(.12f);
    }
    return g;
}

namespace {
const char* graphMath=R"GLSL(
float fxLuma(vec3 x){return dot(x,vec3(.2126,.7152,.0722));}
vec3 fxSafe(vec3 v){return mix(-max(abs(v),vec3(.00001)),max(abs(v),vec3(.00001)),greaterThanEqual(v,vec3(0)));}
vec3 fxHash(vec3 p){
    p=fract(p*vec3(.1031,.1030,.0973));
    p+=dot(p,p.yxz+33.33);
    return fract((p.xxy+p.yxx)*p.zyx);
}
float fxNoise(vec3 p){
    vec3 i=floor(p),u=fract(p);
    u=u*u*u*(u*(u*6.-15.)+10.);
    vec3 x=vec3(1,0,0),y=vec3(0,1,0),z=vec3(0,0,1);
    return mix(mix(mix(fxHash(i).x,fxHash(i+x).x,u.x),mix(fxHash(i+y).x,fxHash(i+x+y).x,u.x),u.y),
               mix(mix(fxHash(i+z).x,fxHash(i+z+x).x,u.x),mix(fxHash(i+y+z).x,fxHash(i+x+y+z).x,u.x),u.y),u.z);
}
float fxFractal(vec3 p,float detail){
    float size=max(length(dFdx(p)),length(dFdy(p)));
    float value=0.,weight=0.,a=1.;
    const mat3 turn=mat3(.8,.6,0.,-.48,.64,.6,.36,-.48,.8);
    for(int octave=0;octave<6;++octave){
        value+=mix(fxNoise(p),.5,smoothstep(.35,1.3,size))*a;
        weight+=a;a*=clamp(detail,.0,.98);
        p=turn*p*2.03+vec3(19.2,5.6,68.3);
        size*=2.03;
    }
    return value/weight;
}
float fxCells(vec3 p,float amount){
    vec3 i=floor(p),f=fract(p);
    float value=4.;
    for(int z=-1;z<=1;++z)for(int y=-1;y<=1;++y)for(int x=-1;x<=1;++x){
        vec3 n=vec3(float(x),float(y),float(z));
        vec3 r=n+mix(vec3(.5),fxHash(i+n),clamp(amount,0.,1.))-f;
        value=min(value,dot(r,r));
    }
    return mix(min(1.,sqrt(value)),.5,smoothstep(.35,1.2,length(fwidth(p))));
}
float fxChecker(vec2 p){
    vec2 w=max(fwidth(p),vec2(.0001));
    vec2 mask=(abs(fract(.5*(p+.5*w))-.5)-abs(fract(.5*(p-.5*w))-.5))*2./w;
    return clamp(.5-.5*mask.x*mask.y,0.,1.);
}
float fxWave(vec3 p,float scale,float phase,float distortion){
    float x=(p.x*scale+distortion*(fxFractal(p*2.,.57)-.5))*6.2831853+phase;
    return .5+.5*sin(x)*(1.-smoothstep(.75,4.2,fwidth(x)));
}
vec3 fxTile(vec3 p,float scale,float angle,float x,float y){
    vec2 sc=vec2(sin(radians(angle)),cos(radians(angle)));
    return vec3(mat2(sc.y,sc.x,-sc.x,sc.y)*(p.xy-.5)*scale+.5+vec2(x,y),p.z*scale);
}
vec3 fxBump(vec3 n,vec3 p,float h){
    vec3 px=dFdx(p),py=dFdy(p);
    vec3 rx=cross(py,n),ry=cross(n,px);
    float det=dot(px,rx);
    vec3 gradient=(rx*dFdx(h)+ry*dFdy(h))*sign(det)/max(abs(det),1.e-10);
    return normalize(n-gradient*min(1.,3./max(length(gradient),.0001)));
}
)GLSL";
}
bool MaterialGraph::Code::inject(std::string& frag,std::string& error)const{
    const std::string decl="// FLUX_GRAPH_DECLARATIONS",entry="// FLUX_GRAPH_EVALUATE";
    auto a=frag.find(decl),b=frag.find(entry);
    if(a==frag.npos || b==frag.npos || a>=b)
        return fail(error,"Restore both FLUX_GRAPH markers in space_surface.frag");
    frag.replace(b,entry.size(),body);
    frag.replace(a,decl.size(),functions);
    return true;
}
bool MaterialGraph::compile(Code& result,std::string& error)const{
    if(!validate(error))return false;
    Code code;
    std::unordered_map<int,std::string> symbols;
    std::string samplers;
    auto param=[&](V v){
        int index=int(code.parameters.size());
        code.parameters.emplace_back(v);
        return "fxData["+std::to_string(index)+"]";
    };
    // Topological generation visits each reachable node once, including sources with fan-out.
    std::function<std::string(const Node&)> emit=[&](const Node& n)->std::string{
        if(symbols.count(n.id))return symbols.at(n.id);
        std::string arg[Ports];
        for(int p=0;p<n.spec().count();++p){
            auto& desc=n.spec().inputs[p];
            if(n.kind==Kind::Surface && p==4 && !n.from[p])continue;
            if(n.from[p]){
                auto& input=*get(n.from[p]);
                arg[p]=emit(input);
                if(desc.type==Type::Value && input.spec().result!=Type::Value)arg[p]="vec3(fxLuma("+arg[p]+"))";
            }else if(desc.type==Type::Vector)arg[p]="vec3(uv,0.)";
            else arg[p]=param(desc.type==Type::Value || desc.type==Type::Any?V(n.value[p].x):n.value[p]);
        }
        auto x=[&](int i){return arg[i]+".x";};
        auto& a=arg[0];auto& b=arg[1];
        std::string expression;
        switch(n.kind){
            case Kind::Surface:
                code.body+="    baseAlbedo = clamp("+a+", 0., 1.);\n";
                code.body+="    rough = clamp("+x(1)+", .04, 1.);\n";
                code.body+="    matMetal = clamp("+x(2)+", 0., 1.);\n";
                code.body+="    matGlow = clamp("+arg[3]+", 0., 256.);\n";
                if(n.from[4])code.body+="    N = fxBump(N,FragPos,"+x(4)+");\n";
                return {};
            case Kind::Color:case Kind::Number:expression=a;break;
            case Kind::UV:expression="vec3(uv,0.)";break;
            case Kind::Object:expression="fxLocalPosition";break;
            case Kind::World:expression="FragPos";break;
            case Kind::Normal:expression="N";break;
            case Kind::Time:expression="vec3(uTime*"+x(0)+")";code.animated=true;break;
            case Kind::Albedo:expression="fxBase("+a+".xy)";break;
            case Kind::Image:{
                if(n.texture.empty()){expression="vec3(1.)";break;}
                auto it=std::find(code.images.begin(),code.images.end(),n.texture);
                int i=int(it-code.images.begin());
                std::string sampler="fxImage"+std::to_string(i);
                if(it==code.images.end()){
                    samplers+="uniform sampler2D "+sampler+";\nuniform bool "+sampler+"Ready;\n";
                    code.images.push_back(n.texture);
                }
                expression=sampler+"Ready ? pow(texture("+sampler+","+a+".xy).rgb,vec3(2.2)) : vec3(1.)";
                break;
            }
            case Kind::Tile:expression="fxTile("+a+","+x(1)+","+x(2)+","+x(3)+","+x(4)+")";break;
            case Kind::Noise:expression="vec3(fxFractal("+a+"*"+x(1)+"+"+x(3)+","+x(2)+"))";break;
            case Kind::Cells:expression="vec3(fxCells("+a+"*"+x(1)+","+x(2)+"))";break;
            case Kind::Checker:expression="vec3(fxChecker("+a+".xy*"+x(1)+"))";break;
            case Kind::Stripes:expression="vec3(fxWave("+a+","+x(1)+","+x(2)+","+x(3)+"))";break;
            case Kind::Fresnel:expression="vec3(mix(pow(1.-clamp(dot(N,V),0.,1.),max(.001,"+x(0)+")),1.,"+x(1)+"))";break;
            case Kind::Sine:expression="vec3(.5+.5*sin("+x(0)+"))";break;
            case Kind::Add:expression=a+"+"+b;break;
            case Kind::Subtract:expression=a+"-"+b;break;
            case Kind::Multiply:expression=a+"*"+b;break;
            case Kind::Divide:expression=a+"/fxSafe("+b+")";break;
            case Kind::Power:expression="pow(max("+a+",vec3(0.)),vec3(max(.001,"+x(1)+")))";break;
            case Kind::Blend:expression="mix("+a+","+b+",clamp("+x(2)+",0.,1.))";break;
            case Kind::Ramp:expression="mix("+b+","+arg[2]+",smoothstep("+x(3)+",max("+x(3)+"+.0001,"+x(4)+"),"+x(0)+"))";break;
            case Kind::Invert:expression="1.-"+a;break;
            case Kind::Clamp:expression="clamp("+a+",min("+x(1)+","+x(2)+"),max("+x(1)+","+x(2)+"))";break;
            case Kind::Dot:expression="vec3(dot("+a+","+b+"))";break;
            case Kind::Channel:expression="vec3("+a+"[int(clamp(round("+x(1)+"),0.,2.))])";break;
            default:break;
        }
        std::string name="fxNode"+std::to_string(n.id);
        code.body+="    vec3 "+name+" = clamp("+expression+", -65504., 65504.); // "+n.spec().label+"\n";
        symbols.emplace(n.id,name);
        return name;
    };
    for(auto& n:nodes)if(n.kind==Kind::Surface)emit(n);
    if(code.images.size()>MaxImages)return fail(error,"Use up to eight different images per material");
    if(code.parameters.size()>160)return fail(error,"Too many parameters for the GL 3.3 material layout");
    code.functions="uniform float uTime;\n"+samplers;
    if(!code.parameters.empty())
        code.functions+="uniform vec3 fxData["+std::to_string(code.parameters.size())+"];\n";
    code.functions+=graphMath;
    result=std::move(code);return true;
}
} // namespace Flux
