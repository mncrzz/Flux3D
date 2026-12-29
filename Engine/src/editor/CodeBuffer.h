#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <string_view>
#include <vector>

namespace Flux {
class CodeBuffer {
public:
    using Index=std::size_t;
    struct Selection {Index anchor=0,caret=0;};
    enum class Motion {Left,Right,Up,Down,Home,End,PageUp,PageDown};
    enum class Style : uint8_t {Text,Keyword,Number,Literal,Comment,Call,Library,Directive};
    struct Token {Index first,last;Style style;};
    struct Line {Index start;uint8_t mode;};
    explicit CodeBuffer(bool shader=false):glsl(shader){}
    void load(std::string source);
    void markSaved();
    bool dirty() const {return dirtyFlag;}
    const std::string& value()const{return source;}
    std::string_view row(int line)const;
    int rows()const{return int(lines.size());}
    Index at(int r,int col)const;
    int rowAt(Index byte)const;
    int column(Index byte)const;
    Index first()const;
    Index last()const;
    Index caret()const{return cursor.caret;}
    bool selected()const{return cursor.anchor!=cursor.caret;}
    std::string selection()const;
    void select(Index anchor,Index caret);
    void point(Index byte,bool extend=false);
    void go(int line);
    void selectWord(Index byte);
    void selectLine(int row);
    void move(Motion motion,bool extend,bool ctrl,int page);
    void enter();
    void indent(bool remove);
    void comment();
    void duplicate();
    void replace(Index start,Index stop,std::string text,bool typed=false);
    void insert(std::string text,bool typed=false);
    void type(const std::string& text);
    void erase(bool back,bool word);
    bool undo(bool redo=false);
    Index wordEdge(Index pos,bool right)const;
    std::vector<Index> find(std::string_view pattern,bool matchCase)const;
    int replaceAll(std::string_view pattern,std::string_view replacement,bool matchCase);
    void tokens(int line,std::vector<Token>& out)const;
    Index matchingBracket()const;
    int widest=0;
    uint64_t revision=0;
    bool glsl=false;
private:
    struct Change{
        Index start;
        std::string oldValue,newValue;
        Selection before,after;
        bool typing;
    };
    void index();
    void modifyLines(bool indent,bool remove);
    Index next(Index i)const;
    Index prev(Index i)const;
    Index valid(Index i)const;
    Selection cursor;
    int preferred=-1;
    std::string source,saved;
    bool dirtyFlag=false;
    std::vector<Line> lines{{0,0}};
    std::deque<Change> past,future;
    Index historyBytes=0;
};
} // namespace Flux
