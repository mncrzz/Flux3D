#include "editor/CodeBuffer.h"
#include <iostream>
#include <stdexcept>
using namespace Flux;
static int checks=0;
void check(bool ok,const char* why){
    if(!ok)throw std::runtime_error(why);
    ++checks;
}
int main()try{
    CodeBuffer b;
    b.load(u8"Пять\r\nстрок\n\tlocal x");
    check(b.rows()==3 && b.row(0)==u8"Пять" && !b.dirty(),"UTF-8, CRLF");
    b.point(b.at(0,3));b.erase(true,false);
    check(b.row(0)==u8"Пяь" && b.column(b.caret())==2,"erase one code point");
    b.undo();check(!b.dirty() && b.column(b.caret())==3,"undo UTF-8 selection");
    b.go(3);check(b.column(b.at(2,5))==5,"tabs");
    b.select(0,b.at(2,0));b.comment();
    check(b.row(1)==u8"-- строк" && b.row(2)=="\tlocal x","block comment");
    b.comment();check(!b.dirty(),"uncomment");
    b.load("");b.type("{");b.enter();
    check(b.value()=="{\n    \n}" && b.caret()==6,"inner braces");
    check(b.undo() && b.value()=="{}" && b.caret()==1,"undo indentation");
    b.erase(true,false);check(b.value().empty(),"remove auto pair");
    b.load("local a = 'text'\n--[[\nfunction\n]]");
    std::vector<CodeBuffer::Token> tokens;
    b.tokens(0,tokens);check(tokens.front().style==CodeBuffer::Style::Keyword,"keyword");
    b.tokens(2,tokens);check(tokens.size()==1 && tokens.front().style==CodeBuffer::Style::Comment,"long Lua comment");
    b.load("abc\nabcdef\nabc");
    b.point(2);b.move(CodeBuffer::Motion::Down,false,false,8);
    check(b.caret()==6,"vertical position");
    b.point(0);b.duplicate();check(b.rows()==4 && b.row(1)=="abc","duplicate");
    check(b.replaceAll("AbC","x",false)==4 && b.row(2)=="xdef","find and replace");
    b.undo();b.type("a");check(!b.undo(true),"branch after undo");
    b.load("");for(char c:std::string("change"))b.type(std::string(1,c));
    check(b.undo() && b.value().empty() && b.undo(true) && b.value()=="change","typing grouping");
    b.load(std::string(120000,'x')+"\nprint('ok')");
    b.go(2);b.selectWord(b.caret());
    check(b.selection()=="print" && b.first()==120001,"no 16K / 64K truncation");
    b.insert("hello");b.markSaved();check(!b.dirty() && b.undo() && b.dirty(),"saved state");
    b.load("function update(dt)");b.point(b.value().size());b.enter();
    check(b.row(1)=="    ","Lua indentation");
    b.load("f(g(x))");b.point(1);check(b.matchingBracket()==6,"nested brackets");
    std::cout<<checks<<" code editor tests passed\n";
    return 0;
}catch(std::exception& e){std::cerr<<"After "<<checks<<" tests: "<<e.what()<<'\n';return 1;}
