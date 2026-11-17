// 你写的回归测试放在这里。这里不会预先给出能揭示答案的断言。
#include "lab.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

void expect(bool condition,const std::string& reason) {
    if (!condition) throw std::runtime_error(reason);
}
void near(double actual,double expected,double eps=1e-8) {
    expect(std::isfinite(actual) && std::abs(actual-expected)<=eps,
           "expected "+std::to_string(expected)+", actual "+std::to_string(actual));
}

int main() {
    int checks=0;
    try {
        // TODO: 构造输入 -> 调用 hunt:: 接口 -> expect/near 断言 -> ++checks。
        // 不要只看程序是否崩溃，也不要用被测函数计算 expected。
        if (!checks) {
            std::cerr<<"NOT TESTED: 请先添加至少一个测试，并递增 checks。\n";
            return 2;
        }
        std::cout<<"PASS student tests ("<<checks<<" groups)\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr<<"FAIL student assertion: "<<error.what()<<'\n';
        return 1;
    }
}
