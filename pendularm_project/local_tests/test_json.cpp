#include "json.hpp"
// 中文导读：测试 JSON 语法、Unicode、无损数字与消息路由的边界行为。
#include "middleware.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace pendularm;
void check(bool ok,const char* message) { if (!ok) throw std::runtime_error(message); }
void invalid(const std::string& s) {
    bool rejected=false; try { (void)Json::parse(s); } catch (const std::exception&) { rejected=true; }
    check(rejected,"accepted invalid JSON");
}
int main() {
    auto j=Json::parse(R"({"null":null,"bool":true,"items":[-0,1.2e+09,184467440737095516170001],"s":"\uD83D\uDE00\n\u0000"})");
    check(j.at("items").array()[2].dump()=="184467440737095516170001","large number lost precision");
    check(j.at("items").array()[1].dump()=="1.2e+09","number lexeme changed");
    check(j.at("s").string()==std::string("\xf0\x9f\x98\x80\n\0",6),"Unicode decoding failed");
    check(Json::parse(j.dump()).dump()==j.dump(),"round trip failed");
    for (auto s:{"", "{", "[1,]", "{\"a\":1,}", "01", "+1", "1.", "1e", "1e+", "--1", "NaN", "true false", "[1 2]", "\"\\uD800\"", "\"\\uDC00\"", "\"\\x00\"", "\"\n\""}) invalid(s);
    invalid(std::string("\"\xc0\x80\""));
    invalid(std::string("\"\xed\xa0\x80\""));
    invalid(std::string("\"\xf4\x90\x80\x80\""));
    invalid(std::string("\"\xe2\x82\""));
    invalid(std::string(130,'[')+"0"+std::string(130,']'));
    check(std::abs(Json::number(1.25).number()-1.25)<1e-15,"double round trip failed");
    check(Json::number(INFINITY).is_null(),"nonfinite number must be null");
    // Exercise the local-node path, including queued nested publications and
    // callbacks disconnecting themselves without invalidating router iterators.
    Router router(std::chrono::milliseconds(1));
    int publications=0;
    Router::Endpoint a=0;
    a=router.connect([&](const Json& m) {
        if (m.at("op").string()=="publish") {
            ++publications;
            router.receive(a,Json::Object{{"op","publish"},{"topic","/x"},{"msg",true}});
        }
    });
    router.receive(a,Json::Object{{"op","subscribe"},{"topic","/x"},{"type","test"}});
    router.receive(a,Json::Object{{"op","publish"},{"topic","/x"},{"msg",Json()}});
    check(publications==0,"publication was recursive");
    router.drain(3); check(publications==3,"drain budget not honored");
    router.disconnect(a); router.drain();
    std::vector<Json> replies;
    auto caller=router.connect([&](const Json& m){replies.push_back(m);});
    auto provider=router.connect([](const Json&){});
    router.receive(provider,Json::Object{{"op","advertise_service"},{"service","/s"},{"type","test"}});
    router.receive(caller,Json::Object{{"op","call_service"},{"service","/s"},{"id",Json::Array{true,Json()}},{"args",Json()}});
    router.expire(Router::Clock::now()+std::chrono::seconds(1));
    check(replies.size()==1 && !replies[0].at("result").boolean(),"local service timeout failed");
    Router::Endpoint self=0;
    self=router.connect([&](const Json&){router.disconnect(self);});
    router.receive(self,Json::Object{{"op","subscribe"},{"topic","/x"},{"type","test"}});
    std::cout<<"JSON and local-router checks passed\n";
}
