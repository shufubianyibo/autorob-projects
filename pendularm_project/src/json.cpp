#include "json.hpp"
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace pendularm {
namespace {
// 验证 UTF-8：拒绝过长编码、代理码点、截断序列和超过 U+10FFFF 的码点。
bool utf8(const std::string& s) {
    for (std::size_t i=0; i<s.size();) {
        unsigned char c=s[i++];
        if (c<0x80) continue;
        unsigned cp=0, count=0, minimum=0;
        if (c>=0xc2 && c<=0xdf) { cp=c&31; count=1; minimum=0x80; }
        else if (c>=0xe0 && c<=0xef) { cp=c&15; count=2; minimum=0x800; }
        else if (c>=0xf0 && c<=0xf4) { cp=c&7; count=3; minimum=0x10000; }
        else return false;
        if (s.size()-i<count) return false;
        while (count--) { unsigned char d=s[i++]; if ((d&0xc0)!=0x80) return false; cp=(cp<<6)|(d&63); }
        if (cp<minimum || cp>0x10ffff || (cp>=0xd800 && cp<=0xdfff)) return false;
    }
    return true;
}
void append_utf8(std::string& s, unsigned c) {
    if (c<0x80) s+=static_cast<char>(c);
    else if (c<0x800) { s+=static_cast<char>(0xc0|(c>>6)); s+=static_cast<char>(0x80|(c&63)); }
    else if (c<0x10000) { s+=static_cast<char>(0xe0|(c>>12)); s+=static_cast<char>(0x80|((c>>6)&63)); s+=static_cast<char>(0x80|(c&63)); }
    else { s+=static_cast<char>(0xf0|(c>>18)); s+=static_cast<char>(0x80|((c>>12)&63)); s+=static_cast<char>(0x80|((c>>6)&63)); s+=static_cast<char>(0x80|(c&63)); }
}
std::string quote(const std::string& s) {
    if (!utf8(s)) throw std::runtime_error("invalid UTF-8 string");
    std::string out="\"";
    constexpr char hex[]="0123456789abcdef";
    for (unsigned char c : s) {
        if (c=='"' || c=='\\') { out+='\\'; out+=static_cast<char>(c); }
        else if (c<0x20) { out+="\\u00"; out+=hex[c>>4]; out+=hex[c&15]; }
        else out+=static_cast<char>(c);
    }
    return out+'"';
}
}
class JsonParser {
    const std::string& s;
    std::size_t p=0;
    [[noreturn]] void fail() const { throw std::runtime_error("invalid JSON at byte "+std::to_string(p)); }
    void ws() { while (p<s.size() && (s[p]==' ' || s[p]=='\t' || s[p]=='\r' || s[p]=='\n')) ++p; }
    bool take(char c) { if (p<s.size() && s[p]==c) { ++p; return true; } return false; }
    unsigned hex4() {
        unsigned x=0;
        for (int i=0;i<4;++i) {
            if (p==s.size()) fail();
            char c=s[p++]; unsigned d;
            if (c>='0' && c<='9') d=c-'0';
            else if (c>='a' && c<='f') d=c-'a'+10;
            else if (c>='A' && c<='F') d=c-'A'+10;
            else fail();
            x=(x<<4)|d;
        }
        return x;
    }
    std::string string() {
        if (!take('"')) fail();
        std::string out;
        while (p<s.size()) {
            unsigned char c=s[p++];
            if (c=='"') { if (!utf8(out)) fail(); return out; }
            if (c<0x20) fail();
            if (c!='\\') { out+=static_cast<char>(c); continue; }
            if (p==s.size()) fail();
            switch (s[p++]) {
                case '"': out+='"'; break; case '\\': out+='\\'; break; case '/': out+='/'; break;
                case 'b': out+='\b'; break; case 'f': out+='\f'; break; case 'n': out+='\n'; break;
                case 'r': out+='\r'; break; case 't': out+='\t'; break;
                case 'u': {
                    // UTF-16 高代理必须配对低代理，组合后再编码为 UTF-8。
                    unsigned cp=hex4();
                    if (cp>=0xd800 && cp<=0xdbff) {
                        if (!take('\\') || !take('u')) fail();
                        unsigned lo=hex4(); if (lo<0xdc00 || lo>0xdfff) fail();
                        cp=0x10000+((cp-0xd800)<<10)+(lo-0xdc00);
                    } else if (cp>=0xdc00 && cp<=0xdfff) fail();
                    append_utf8(out,cp); break;
                }
                default: fail();
            }
        }
        fail();
    }
    Json value(unsigned depth) {
        if (depth>128) fail();
        ws(); if (p==s.size()) fail();
        if (s[p]=='"') return Json(string());
        if (take('{')) {
            Json::Object o; ws(); if (take('}')) return Json(std::move(o));
            do { ws(); auto key=string(); ws(); if (!take(':')) fail(); o[key]=value(depth+1); ws(); if (take('}')) return Json(std::move(o)); } while (take(','));
            fail();
        }
        if (take('[')) {
            Json::Array a; ws(); if (take(']')) return Json(std::move(a));
            do { a.push_back(value(depth+1)); ws(); if (take(']')) return Json(std::move(a)); } while (take(','));
            fail();
        }
        for (auto token : {std::string_view("true"),std::string_view("false"),std::string_view("null")}) {
            if (s.compare(p,token.size(),token)==0) { p+=token.size(); if (token=="null") return Json(); return Json(token=="true"); }
        }
        std::size_t start=p;
        // 按 JSON 数字语法扫描，但保存原始文本，避免巨大数字 ID 经 double 丢精度。
        take('-');
        if (!take('0')) {
            if (p==s.size() || s[p]<'1' || s[p]>'9') fail();
            while (p<s.size() && s[p]>='0' && s[p]<='9') ++p;
        }
        if (take('.')) {
            std::size_t digits=p;
            while (p<s.size() && s[p]>='0' && s[p]<='9') ++p;
            if (p==digits) fail();
        }
        if (take('e') || take('E')) {
            if (!take('+')) take('-');
            std::size_t digits=p;
            while (p<s.size() && s[p]>='0' && s[p]<='9') ++p;
            if (p==digits) fail();
        }
        return Json(JsonNumber{s.substr(start,p-start)});
    }
public:
    explicit JsonParser(const std::string& text) : s(text) {}
    Json parse() { auto v=value(0); ws(); if (p!=s.size()) fail(); return v; }
};
Json Json::parse(const std::string& text) { return JsonParser(text).parse(); }
Json Json::number(double value) {
    // IEEE NaN/inf 输出为合法 JSON null；有限数用足够精度保证 double 往返。
    if (!std::isfinite(value)) return Json();
    std::ostringstream s; s.imbue(std::locale::classic());
    s<<std::setprecision(std::numeric_limits<double>::max_digits10)<<value;
    return Json(JsonNumber{s.str()});
}
double Json::number() const {
    // 只有需要数学运算时才转 double；超出有限范围抛异常，不影响 ID 原样转发。
    std::istringstream s(std::get<JsonNumber>(value_).text); s.imbue(std::locale::classic());
    double n; if (!(s>>n) || !std::isfinite(n)) throw std::runtime_error("JSON number outside finite double range");
    return n;
}
const Json* Json::find(const std::string& key) const {
    if (!is_object()) return nullptr;
    auto i=object().find(key); return i==object().end() ? nullptr : &i->second;
}
std::string Json::dump() const {
    if (is_null()) return "null";
    if (is_bool()) return boolean()?"true":"false";
    if (is_number()) return std::get<JsonNumber>(value_).text;
    if (is_string()) return quote(string());
    std::string out=is_array()?"[":"{"; bool first=true;
    if (is_array()) for (const auto& v:array()) { if (!first) out+=','; first=false; out+=v.dump(); }
    else for (const auto& kv:object()) { if (!first) out+=','; first=false; out+=quote(kv.first)+':'+kv.second.dump(); }
    return out+(is_array()?']':'}');
}
} // namespace pendularm
