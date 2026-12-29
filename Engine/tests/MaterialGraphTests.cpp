#include "renderer/MaterialGraph.h"
#include <iostream>
#include <limits>
#include <cmath>
#include <cstdlib>
using G=Flux::MaterialGraph;
using K=G::Kind;
static int checks=0;
#define CHECK(test) do{++checks;if(!(test)){std::cerr<<"Line "<<__LINE__<<" failed: "<<#test<<"\n";return 1;}}while(false)
int main(){
    std::string err;
    G::Code code;
    for(int i=0;i<G::Presets;i++){
        G g=G::example(i),parsed;
        CHECK(g.validate(err));
        auto text=g.serialize();
        CHECK(parsed.parse(text,err));
        CHECK(parsed.serialize()==text);
        CHECK(parsed.compile(code,err));
        CHECK(code.animated==(i==4));
        CHECK(code.body.find("matMetal")!=std::string::npos);
        auto frag=std::string("// FLUX_GRAPH_DECLARATIONS\nvoid main(){// FLUX_GRAPH_EVALUATE\n}");
        CHECK(code.inject(frag,err));
        CHECK(frag.find("FLUX_GRAPH_")==std::string::npos);
        CHECK(!code.inject(frag,err));
    }
    for(int i=1;i<int(K::Count);++i){
        G g;
        int s=g.add(K::Surface,{}),k=g.add(K(i),{});
        CHECK(g.connect(k,s,0,err));
        CHECK(g.compile(code,err));
        CHECK(code.body.find("vec3 fxNode"+std::to_string(k)+" = ")!=std::string::npos);
    }
    G g=G::example(0);
    int s=g.nodes.front().id,base=g.nodes.back().id;
    int a=g.add(K::Multiply,{}),b=g.add(K::Add,{}),c=g.add(K::Tile,{});
    CHECK(g.connect(base,a,0,err) && g.connect(a,b,1,err));
    CHECK(!g.connect(b,a,0,err) && g.get(a)->from[0]==base);
    CHECK(!g.connect(a,a,0,err));
    CHECK(!g.connect(base,c,0,err));
    CHECK(!g.connect(999,c,0,err));
    CHECK(!g.connect(s,a,0,err));
    CHECK(!g.connect(a,s,5,err));
    CHECK(!g.remove(s) && !g.duplicate(s) && !g.add(K::Surface,{}));
    CHECK(g.connect(a,b,0,err) && g.connect(b,s,1,err));
    int copy=g.duplicate(a);
    CHECK(copy!=a && g.get(copy)->from[0]==base);
    CHECK(g.compile(code,err));
    const auto declaration="vec3 fxNode"+std::to_string(a)+" =";
    CHECK(code.body.find(declaration)!=std::string::npos && code.body.find(declaration)==code.body.rfind(declaration));
    auto previous=code;
    g.get(base)->value[0].y=.785f;
    CHECK(g.compile(code,err) && code.body==previous.body && code.parameters!=previous.parameters);
    CHECK(g.remove(a) && !g.get(b)->from[0] && !g.get(b)->from[1]);
    int image=g.add(K::Image,{});
    g.get(image)->texture=u8"Камень 02.png";
    CHECK(g.connect(image,s,0,err) && g.compile(code,err) && code.images.size()==1);
    auto text=g.serialize();
    CHECK(g.parse(text,err) && g.get(image)->texture==u8"Камень 02.png");
    CHECK(!g.parse(text.substr(0,text.size()/2),err) && g.serialize()==text);
    CHECK(!g.parse(text+"???",err) && g.serialize()==text);
    CHECK(!g.parse("fluxmat 1 12456789",err));
    CHECK(!g.parse("fluxmat 1 1\n1 noop 1 2 \"\"",err));
    CHECK(!g.parse("fluxmat 1 1\n1 uv 1 2 \"\"",err));
    CHECK(!g.parse("fluxmat 1 2\n1 uv 1 2 \"\"\n1 uv 1 2 \"\"",err));
    CHECK(!G::validFile("../Name.fluxmat") && G::validFile(u8"Плитка.fluxmat") && !G::validFile("x.png"));
    g.get(image)->texture="../bad.png";CHECK(!g.validate(err));
    g.get(image)->texture="";g.get(copy)->pos.x=std::numeric_limits<float>::quiet_NaN();CHECK(!g.validate(err));
    std::cout<<checks<<" material graph checks passed\n";
}
