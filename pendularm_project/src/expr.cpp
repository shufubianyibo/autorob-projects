#include "expr.hpp"
#include <cmath>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>

namespace pendularm {
// 递归下降解析器将表达式编译成后缀指令；后续每个积分子阶段只需栈求值。
// 本项目规定一元负号优先于幂：-2^2 = (-2)^2 = 4，应以题目规范为准。
class ExpressionParser {
    using Op=Expression::Op;
    const std::string& source_;
    std::vector<Expression::Instruction>& code_;
    std::size_t pos_=0;
    [[noreturn]] void error(const std::string& why) const {
        throw std::invalid_argument("expression at byte "+std::to_string(pos_)+": "+why);
    }
    void whitespace() {
        while (pos_<source_.size() && (source_[pos_]==' ' || source_[pos_]=='\t' ||
               source_[pos_]=='\n' || source_[pos_]=='\r')) ++pos_;
    }
    bool take(char c) {
        whitespace();
        if (pos_<source_.size() && source_[pos_]==c) { ++pos_; return true; }
        return false;
    }
    static bool digit(char c) { return c>='0' && c<='9'; }
    static bool letter(char c) { return (c>='a' && c<='z') || (c>='A' && c<='Z'); }
    void emit(Op op,double value=0) {
        if (code_.size()>=4096) error("expression exceeds 4096 instructions");
        code_.push_back({op,value});
    }
    void depth(unsigned n) const { if (n>128) error("nesting exceeds 128"); }
    void sum(unsigned d) {
        // 加减、乘除通过循环实现左结合，例如 8/4/2 = (8/4)/2。
        product(d);
        for (;;) {
            if (take('+')) { product(d); emit(Op::add); }
            else if (take('-')) { product(d); emit(Op::sub); }
            else return;
        }
    }
    void product(unsigned d) {
        power(d);
        for (;;) {
            if (take('*')) { power(d); emit(Op::mul); }
            else if (take('/')) { power(d); emit(Op::div); }
            else return;
        }
    }
    void power(unsigned d) {
        // 幂的右操作数递归调用 power，故 2^3^2 = 2^(3^2)，不能改成循环左结合。
        depth(d); unary(d);
        if (take('^')) { power(d+1); emit(Op::power); }
    }
    void unary(unsigned d) {
        depth(d);
        if (take('-')) { unary(d+1); emit(Op::neg); }
        else atom(d);
    }
    void atom(unsigned d) {
        // 原子包括括号表达式、数字、变量 t，以及单参数函数。
        whitespace();
        if (take('(')) { sum(d+1); if (!take(')')) error("expected )"); return; }
        if (pos_==source_.size()) error("expected operand");
        if (digit(source_[pos_]) || source_[pos_]=='.') {
            auto start=pos_; bool digits=false;
            while (pos_<source_.size() && digit(source_[pos_])) { ++pos_; digits=true; }
            if (pos_<source_.size() && source_[pos_]=='.') {
                ++pos_;
                while (pos_<source_.size() && digit(source_[pos_])) { ++pos_; digits=true; }
            }
            if (!digits) error("expected numeric literal");
            if (pos_<source_.size() && (source_[pos_]=='e' || source_[pos_]=='E')) {
                ++pos_;
                if (pos_<source_.size() && (source_[pos_]=='+' || source_[pos_]=='-')) ++pos_;
                auto exponent=pos_;
                while (pos_<source_.size() && digit(source_[pos_])) ++pos_;
                if (pos_==exponent) error("expected exponent digits");
            }
            std::istringstream input(source_.substr(start,pos_-start));
            input.imbue(std::locale::classic()); double value;
            if (!(input>>value) || !std::isfinite(value)) error("literal outside finite double range");
            emit(Op::literal,value); return;
        }
        if (letter(source_[pos_])) {
            auto start=pos_;
            while (pos_<source_.size() && letter(source_[pos_])) ++pos_;
            auto name=source_.substr(start,pos_-start);
            if (name=="t") { emit(Op::time); return; }
            static const std::map<std::string,Op> functions{
                {"sin",Op::sin},{"cos",Op::cos},{"tan",Op::tan},{"exp",Op::exp},
                {"sqrt",Op::sqrt},{"ln",Op::ln},{"abs",Op::abs}};
            auto fn=functions.find(name);
            if (fn==functions.end()) error("unknown identifier "+name);
            if (!take('(')) error("expected ( after function");
            sum(d+1); if (!take(')')) error("expected ) after argument");
            emit(fn->second); return;
        }
        error("unexpected character");
    }
public:
    ExpressionParser(const std::string& source,std::vector<Expression::Instruction>& code)
        : source_(source),code_(code) {}
    void parse() {
        // 必须消耗全部输入；只解析合法前缀会错误接受 "1 2"、"t)" 等。
        if (source_.size()>8192) error("expression exceeds 8192 bytes");
        sum(0); whitespace();
        if (pos_!=source_.size()) error("trailing input or missing operator");
    }
};
Expression::Expression(const std::string& source) { ExpressionParser(source,code_).parse(); }
double Expression::evaluate(double t) const {
    // 后缀求值先弹右操作数 b，再弹左操作数 a；减法和除法不能交换次序。
    // sqrt(-1)、1/0 的 IEEE 非有限值保留到 JSON 输出层处理。
    std::vector<double> stack; stack.reserve(code_.size());
    for (const auto& instruction:code_) {
        auto op=instruction.op;
        if (op==Op::literal) { stack.push_back(instruction.value); continue; }
        if (op==Op::time) { stack.push_back(t); continue; }
        double b=stack.back(); stack.pop_back();
        if (op>=Op::add && op<=Op::power) {
            double a=stack.back(); stack.pop_back();
            switch (op) {
                case Op::add: b=a+b; break; case Op::sub: b=a-b; break;
                case Op::mul: b=a*b; break; case Op::div: b=a/b; break;
                case Op::power: b=std::pow(a,b); break; default: break;
            }
        } else {
            switch (op) {
                case Op::neg: b=-b; break;
                case Op::sin: b=std::sin(b); break; case Op::cos: b=std::cos(b); break;
                case Op::tan: b=std::tan(b); break; case Op::exp: b=std::exp(b); break;
                case Op::sqrt: b=std::sqrt(b); break; case Op::ln: b=std::log(b); break;
                case Op::abs: b=std::abs(b); break; default: break;
            }
        }
        stack.push_back(b);
    }
    return stack.back();
}
}
