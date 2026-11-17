#pragma once
#include <string>
#include <vector>

namespace pendularm {
// 表达式只编译一次；后缀指令用栈迭代求值，不改解析结果。
class Expression {
public:
    explicit Expression(const std::string& source);
    double evaluate(double t) const;
private:
    enum class Op { literal, time, add, sub, mul, div, power, neg,
                    sin, cos, tan, exp, sqrt, ln, abs };
    struct Instruction { Op op; double value=0; };
    std::vector<Instruction> code_;
    friend class ExpressionParser;
};
}
