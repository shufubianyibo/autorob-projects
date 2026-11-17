#pragma once
#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

namespace test {
inline void near(double actual,double expected,double tolerance,const std::string& context) {
    if (!std::isfinite(actual) || std::abs(actual-expected)>tolerance)
        throw std::runtime_error(context+": actual="+std::to_string(actual)+
                                 " expected="+std::to_string(expected));
}
class Suite {
    bool failed_=false;
public:
    template<class Function> void run(const std::string& name,Function function) {
        try {
            function();
            std::cout<<"PASS "<<name<<'\n';
        } catch (const std::exception& error) {
            failed_=true;
            std::cout<<"FAIL "<<name<<'\n';
            std::cerr<<name<<": "<<error.what()<<'\n';
        }
    }
    int result() const { return failed_?1:0; }
};
}
