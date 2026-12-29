#include "editor/CodeBuffer.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string_view>
#include <unordered_set>

namespace Flux {
namespace {
using I=CodeBuffer::Index;
using S=CodeBuffer::Style;
bool continuation(char c){return (static_cast<unsigned char>(c)&192)==128;}
bool ident(char c){return std::isalnum((unsigned char)c) || c=='_' || (unsigned char)c>=128;}
bool space(char c){return c==' ' || c=='\t';}
int kind(char c){return ident(c)?1:space(c)?2:c=='\n'?3:4;}
std::string normalize(std::string s){
    if(s.find('\r')==s.npos && s.find('\0')==s.npos)return s;
    I dst=0;
    for(I i=0;i<s.size();i++){
        if(s[i]=='\r' && i+1<s.size() && s[i+1]=='\n')continue;
        if(s[i])s[dst++]=s[i]=='\r'?'\n':s[i];
    }
    s.resize(dst);return s;
}
constexpr std::string_view opens="([{",closes=")]}";
int advance(int col,char ch){return continuation(ch)?col:ch=='\t'?(col+4)&~3:col+1;}
const std::unordered_set<std::string_view> luaKeys={
    "and","break","do","else","elseif","end","false","for","function","goto","if","in","local",
    "nil","not","or","repeat","return","then","true","until","while"
};
const std::unordered_set<std::string_view> libraries={
    "self","math","io","string","table","os","scene","input","camera","physics","softbody",
    "audio","light","render","ui","coroutine","utf8","package","debug","_G"
};
const std::unordered_set<std::string_view> shaderKeys={
    "if","else","for","while","return","discard","uniform","in","out","inout","sampler2D","samplerCube",
    "struct","layout","float","const","int","uint","bool","true","false","break","continue","void","precision",
    "vec2","vec3","vec4","ivec2","ivec3","ivec4","mat2","mat3","mat4","flat","smooth","switch","case","default"
};
// Lex one physical line. Only the continuation mode survives between lines.
uint8_t scan(std::string_view row,bool glsl,uint8_t mode,std::vector<CodeBuffer::Token>* out){
    I i=0,n=row.size();
    while(i<n){
        I start=i;
        S style=S::Text;
        char c=row[i],d=i+1<n?row[i+1]:0;
        if(mode || (glsl && c=='/' && d=='*') || (!glsl && row.substr(i,4)=="--[[") ||
           (!glsl && c=='[' && d=='[')){
            if(!mode){
                mode=glsl?1:c=='-'?2:3;
                i+=mode==2?4:2;
            }
            style=mode==3?S::Literal:S::Comment;
            auto stop=row.find(glsl?"*/":"]]",i);
            if(stop==row.npos)i=n;
            else {mode=0;i=stop+2;}
        }else if((glsl && c=='/' && d=='/') || (!glsl && c=='-' && d=='-')){
            i=n;style=S::Comment;
        }else if(c=='"' || c=='\''){
            ++i;
            while(i<n){
                char curr=row[i++];
                if(curr=='\\' && i<n)++i;
                else if(curr==c)break;
            }
            style=S::Literal;
        }else if(glsl && c=='#'){
            i=n;style=S::Directive;
        }else if(std::isdigit((unsigned char)c) || (c=='.' && std::isdigit((unsigned char)d))){
            ++i;
            while(i<n && (ident(row[i]) || row[i]=='.' ||
                ((row[i]=='+' || row[i]=='-') && (row[i-1]=='e' || row[i-1]=='E'))))++i;
            style=S::Number;
        }else if(ident(c)){
            while(i<n && ident(row[i]))++i;
            if(out){
                auto name=row.substr(start,i-start);
                auto next=row.find_first_not_of(" \t",i);
                if((glsl?shaderKeys:luaKeys).count(name))style=S::Keyword;
                else if(!glsl && libraries.count(name))style=S::Library;
                else if(next<n && row[next]=='(')style=S::Call;
            }
        }else ++i;
        if(out) {
            if(!out->empty() && out->back().style==style)out->back().last=i;
            else out->push_back({start,i,style});
        }
    }
    return mode;
}
}

void CodeBuffer::load(std::string s){
    if(s.compare(0,3,"\xef\xbb\xbf")==0)s.erase(0,3);
    source=normalize(std::move(s));
    saved=source;cursor={};preferred=-1;
    past.clear();future.clear();historyBytes=0;index();
}
void CodeBuffer::markSaved(){
    saved=source;dirtyFlag=false;
    if(!past.empty())past.back().typing=false;
}
void CodeBuffer::index(){
    ++revision;widest=0;
    dirtyFlag=source!=saved;
    lines.clear();uint8_t mode=0;
    I pos=0;
    for(;;){
        I end=source.find('\n',pos);
        auto s=std::string_view(source).substr(pos,end==source.npos?end:end-pos);
        int width=0;
        for(char c:s)width=advance(width,c);
        widest=std::max(widest,width);
        lines.push_back({pos,mode});
        mode=scan(s,glsl,mode,nullptr);
        if(end==source.npos)break;
        pos=end+1;
    }
}
std::string_view CodeBuffer::row(int r)const{
    r=std::clamp(r,0,rows()-1);
    auto end=r+1<rows()?lines[r+1].start-1:source.size();
    return std::string_view(source).substr(lines[r].start,end-lines[r].start);
}
void CodeBuffer::tokens(int r,std::vector<Token>& out)const{
    out.clear();if(r>=0 && r<rows())scan(row(r),glsl,lines[r].mode,&out);
}
int CodeBuffer::rowAt(I i)const{
    return int(std::upper_bound(lines.begin(),lines.end(),i,[](I b,Line l){return b<l.start;})-lines.begin())-1;
}
I CodeBuffer::valid(I i)const{
    i=std::min(i,source.size());
    while(i && i<source.size() && continuation(source[i]))--i;
    return i;
}
I CodeBuffer::prev(I i)const{return i?valid(i-1):0;}
I CodeBuffer::next(I i)const{
    if(i>=source.size())return source.size();
    do{++i;}while(i<source.size() && continuation(source[i]));
    return i;
}
int CodeBuffer::column(I i)const{
    i=valid(i);int col=0;
    for(I a=lines[rowAt(i)].start;a<i;++a)col=advance(col,source[a]);
    return col;
}
I CodeBuffer::at(int r,int col)const{
    r=std::clamp(r,0,rows()-1);
    I i=lines[r].start;
    int x=0;
    for(char ch:row(r)){
        int dest=advance(x,ch);
        if(dest>col && !continuation(ch))return x+dest>2*col?i:i+1;
        x=dest;++i;
    }
    return i;
}
I CodeBuffer::first()const{return std::min(cursor.caret,cursor.anchor);}
I CodeBuffer::last()const{return std::max(cursor.caret,cursor.anchor);}
std::string CodeBuffer::selection()const{return source.substr(first(),last()-first());}
void CodeBuffer::select(I anchor,I pos){
    cursor={valid(anchor),valid(pos)};preferred=-1;
    if(!past.empty())past.back().typing=false;
}
void CodeBuffer::point(I pos,bool extend){select(extend?cursor.anchor:pos,pos);}
void CodeBuffer::go(int line){point(at(line-1,0));}
I CodeBuffer::wordEdge(I pos,bool right)const{
    if(right){
        if(pos<source.size()){
            int k=kind(source[pos]);
            while(pos<source.size() && kind(source[pos])==k)pos=next(pos);
        }
        while(pos<source.size() && space(source[pos]))++pos;
    }else{
        while(pos && space(source[pos-1]))--pos;
        if(pos){
            int k=kind(source[pos-1]);
            while(pos && kind(source[pos-1])==k)pos=prev(pos);
        }
    }
    return pos;
}
void CodeBuffer::selectWord(I byte){
    if(source.empty()){point(0);return;}
    auto i=valid(std::min(source.size()-1,byte)),j=i;
    int k=kind(source[i]);
    while(i && kind(source[i-1])==k)i=prev(i);
    while(j<source.size() && kind(source[j])==k)j=next(j);
    select(i,j);
}
void CodeBuffer::selectLine(int r){
    r=std::clamp(r,0,rows()-1);
    select(lines[r].start,r+1<rows()?lines[r+1].start:source.size());
}
void CodeBuffer::move(Motion m,bool extend,bool ctrl,int page){
    auto i=caret();
    int r=rowAt(i);
    if(m==Motion::Left)point(!extend && selected()?first():ctrl?wordEdge(i,false):prev(i),extend);
    else if(m==Motion::Right)point(!extend && selected()?last():ctrl?wordEdge(i,true):next(i),extend);
    else if(m==Motion::End)point(ctrl?source.size():lines[r].start+row(r).size(),extend);
    else if(m==Motion::Home){
        auto x=row(r).find_first_not_of(" \t");
        auto begin=lines[r].start;
        point(ctrl?0:x==std::string_view::npos || i==begin+x?begin:begin+x,extend);
    }else{
        int dy=m==Motion::Up?-1:m==Motion::Down?1:m==Motion::PageUp?-page:page;
        int goal=preferred<0?column(i):preferred;
        point(at(r+dy,goal),extend);preferred=goal;
    }
}

void CodeBuffer::replace(I a,I b,std::string text,bool typed){
    a=valid(a);b=valid(b);if(a>b)std::swap(a,b);
    text=normalize(std::move(text));
    if(a==b && text.empty())return;
    if(source.compare(a,b-a,text)==0){point(a+text.size());return;}
    Selection after{a+text.size(),a+text.size()};
    bool merge=typed && a==b && !past.empty() && past.back().typing &&
        past.back().after.caret==a && past.back().newValue.size()<160 &&
        kind(past.back().newValue.back())==kind(text.front());
    future.clear();
    historyBytes+=b-a+text.size();
    if(merge){
        auto& edit=past.back();
        edit.after=after;edit.newValue+=text;
    }else{
        past.push_back({a,source.substr(a,b-a),text,cursor,after,typed && a==b && !text.empty()});
        while(past.size()>1 && (past.size()>1536 || historyBytes>16*1024*1024)){
            historyBytes-=past.front().newValue.size()+past.front().oldValue.size();
            past.pop_front();
        }
    }
    source.replace(a,b-a,text);
    cursor=after;preferred=-1;index();
}
void CodeBuffer::insert(std::string text,bool typed){replace(first(),last(),std::move(text),typed);}
void CodeBuffer::type(const std::string& text){
    if(text.size()==1){
        char ch=text[0];auto pos=first();
        bool quote=ch=='"' || ch=='\'';
        if(!selected() && pos<source.size() && source[pos]==ch && (quote || closes.find(ch)!=closes.npos)){
            point(next(pos));return;
        }
        auto bracket=opens.find(ch);
        if((quote || bracket!=opens.npos) && (selected() || pos==source.size() || !ident(source[pos]))){
            char end=quote?ch:closes[bracket];
            auto n=last()-first();
            insert(text+selection()+end);
            select(pos+1,pos+1+n);
            if(!past.empty())past.back().after=cursor;
            return;
        }
    }
    insert(text,true);
}
void CodeBuffer::erase(bool back,bool word){
    if(selected()){insert("");return;}
    I p=caret();
    if(back && p && p<source.size()){
        auto q=opens.find(source[p-1]);
        if((q!=opens.npos && source[p]==closes[q]) ||
           ((source[p]=='"' || source[p]=='\'') && source[p-1]==source[p])){
            replace(p-1,p+1,"");return;
        }
    }
    if(word)replace(p,wordEdge(p,!back),"");
    else replace(p,back?prev(p):next(p),"");
}
void CodeBuffer::enter(){
    auto p=first();
    auto line=std::string_view(source).substr(lines[rowAt(p)].start,p-lines[rowAt(p)].start);
    auto count=line.find_first_not_of(" \t");
    if(count==line.npos)count=line.size();
    std::string indent(line.substr(0,count));
    auto lastChar=line.find_last_not_of(" \t");
    if(lastChar!=line.npos)line=line.substr(0,lastChar+1);
    auto ends=[&](std::string_view word){
        return line.size()>=word.size() && line.substr(line.size()-word.size())==word;
    };
    bool curly=ends("{");
    bool block=curly || (!glsl && (ends("then") || ends(" do") || ends("else") || ends("repeat") ||
                (line.find("function")!=line.npos && ends(")"))));
    std::string addition="\n"+indent+(block?"    ":"");
    if(curly && p<source.size() && source[p]=='}'){
        insert(addition+"\n"+indent);
        point(p+addition.size());past.back().after=cursor;
    }else insert(addition);
}
void CodeBuffer::modifyLines(bool indenting,bool remove){
    int r1=rowAt(first()),r2=rowAt(last());
    if(r2>r1 && lines[r2].start==last())--r2;
    auto a=lines[r1].start,b=lines[r2].start+row(r2).size();
    auto prefix=glsl?"//":"--";
    if(!indenting){
        remove=true;
        for(int i=r1;i<=r2;++i){
            auto line=row(i);auto pos=line.find_first_not_of(" \t");
            if(pos!=line.npos && line.substr(pos,2)!=prefix){remove=false;break;}
        }
    }
    std::string result;
    for(int i=r1;i<=r2;i++){
        if(i>r1)result+='\n';
        std::string line(row(i));
        if(indenting){
            if(remove){
                if(!line.empty() && line[0]=='\t')line.erase(0,1);
                else line.erase(0,std::min<I>(4,line.find_first_not_of(' ')));
            }else line="    "+line;
        }else{
            I at=line.find_first_not_of(" \t");
            if(at!=line.npos){
                if(remove)line.erase(at,line.substr(at+2,1)==" "?3:2);
                else line.insert(at,std::string(prefix)+" ");
            }
        }
        result+=line;
    }
    if(source.compare(a,b-a,result)==0)return;
    auto wasSelected=selected();I pos=caret();
    replace(a,b,result);
    if(wasSelected)select(a,a+result.size());
    else if(result.size()>=b-a)point(pos+result.size()-(b-a));
    else point(pos-std::min(pos-a,(b-a)-result.size()));
    past.back().after=cursor;
}
void CodeBuffer::indent(bool remove){
    if(!selected() && !remove){insert(std::string(4-column(caret())%4,' '));return;}
    modifyLines(true,remove);
}
void CodeBuffer::comment(){modifyLines(false,false);}
void CodeBuffer::duplicate(){
    if(selected()){
        auto start=last();replace(start,start,selection());
        select(start,caret());past.back().after=cursor;
    }else{
        int r=rowAt(caret()),col=column(caret());auto end=lines[r].start+row(r).size();
        replace(end,end,"\n"+std::string(row(r)));
        point(at(r+1,col));past.back().after=cursor;
    }
}
bool CodeBuffer::undo(bool redo){
    auto& from=redo?future:past;
    auto& to=redo?past:future;
    if(from.empty())return false;
    auto edit=std::move(from.back());from.pop_back();
    source.replace(edit.start,redo?edit.oldValue.size():edit.newValue.size(),redo?edit.newValue:edit.oldValue);
    cursor=redo?edit.after:edit.before;preferred=-1;
    edit.typing=false;
    if(redo)historyBytes+=edit.oldValue.size()+edit.newValue.size();
    else historyBytes-=edit.oldValue.size()+edit.newValue.size();
    to.emplace_back(std::move(edit));
    index();return true;
}
std::vector<I> CodeBuffer::find(std::string_view pattern,bool matchCase)const{
    std::vector<I> hits;
    if(pattern.empty())return hits;
    auto lower=[](unsigned char c){return c>='A' && c<='Z'?c+32:int(c);};
    for(I i=0;i+pattern.size()<=source.size();){
        bool match=true;
        for(I j=0;j<pattern.size();++j){
            if(matchCase?source[i+j]!=pattern[j]:lower(source[i+j])!=lower(pattern[j])){match=false;break;}
        }
        if(match){hits.push_back(i);i+=pattern.size();}else ++i;
    }
    return hits;
}
int CodeBuffer::replaceAll(std::string_view pattern,std::string_view replacement,bool matchCase){
    auto hits=find(pattern,matchCase);
    if(hits.empty())return 0;
    std::string next;I start=0;
    for(auto at:hits){
        next.append(source,start,at-start);
        next+=replacement;start=at+pattern.size();
    }
    next.append(source,start,source.size()-start);
    replace(0,source.size(),std::move(next));
    point(hits[0]+replacement.size());
    if(!past.empty())past.back().after=cursor;
    return int(hits.size());
}
I CodeBuffer::matchingBracket()const{
    auto pos=caret();
    if(pos==source.size() || (opens.find(source[pos])==opens.npos && closes.find(source[pos])==closes.npos)){
        if(!pos)return source.npos;
        --pos;
    }
    auto j=opens.find(source[pos]);
    bool forward=j!=opens.npos;
    if(!forward)j=closes.find(source[pos]);
    if(j==opens.npos)return source.npos;
    int count=1;
    for(I n=0;n<32768;++n){
        if(forward){if(++pos>=source.size())break;}
        else if(pos)--pos;else break;
        if(source[pos]==(forward?opens[j]:closes[j]))++count;
        if(source[pos]==(forward?closes[j]:opens[j]) && !--count)return pos;
    }
    return source.npos;
}
} // namespace Flux
