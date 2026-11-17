#pragma once
#include <map>
#include <string>
#include <variant>
#include <vector>

namespace pendularm {
// 中文导读：JSON 值用 variant 区分 null/bool/number/string/array/object。
// 数字原文保存在 JsonNumber 内；number() 才转 double，大整数 ID 转发应保留原文。
// Keep number text lossless: IDs need not fit in a machine integer or double.
struct JsonNumber { std::string text; };
class Json {
public:
    using Array = std::vector<Json>;
    using Object = std::map<std::string, Json>;
    using Value = std::variant<std::nullptr_t, bool, JsonNumber, std::string, Array, Object>;
    Json() : value_(nullptr) {}
    Json(std::nullptr_t) : value_(nullptr) {}
    Json(bool v) : value_(v) {}
    Json(const char* v) : value_(std::string(v)) {}
    Json(std::string v) : value_(std::move(v)) {}
    Json(Array v) : value_(std::move(v)) {}
    Json(Object v) : value_(std::move(v)) {}
    static Json parse(const std::string& text);
    static Json number(double value);
    std::string dump() const;
    bool is_null() const { return std::holds_alternative<std::nullptr_t>(value_); }
    bool is_bool() const { return std::holds_alternative<bool>(value_); }
    bool is_number() const { return std::holds_alternative<JsonNumber>(value_); }
    bool is_string() const { return std::holds_alternative<std::string>(value_); }
    bool is_array() const { return std::holds_alternative<Array>(value_); }
    bool is_object() const { return std::holds_alternative<Object>(value_); }
    bool boolean() const { return std::get<bool>(value_); }
    double number() const;
    const std::string& string() const { return std::get<std::string>(value_); }
    const Array& array() const { return std::get<Array>(value_); }
    const Object& object() const { return std::get<Object>(value_); }
    Object& object() { return std::get<Object>(value_); }
    const Json* find(const std::string& key) const;
    const Json& at(const std::string& key) const { return object().at(key); }
private:
    explicit Json(JsonNumber v) : value_(std::move(v)) {}
    Value value_;
    friend class JsonParser;
};
} // namespace pendularm
