#pragma once

#include <map>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace autorob {

// variant 区分 JSON 六类值；number() 等访问器类型不匹配时返回空指针。
struct JsonValue {
    using Array = std::vector<JsonValue>;
    using Object = std::map<std::string, JsonValue>;
    using Storage = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;

    Storage value{nullptr};
    // Preserve parsed numeric spelling for lossless opaque IDs/topic forwarding.
    // Computed numeric values leave this empty and serialize from their double.
    std::string number_literal;

    JsonValue() = default;
    JsonValue(std::nullptr_t) : value(nullptr) {}
    JsonValue(bool input) : value(input) {}
    JsonValue(double input) : value(input) {}
    JsonValue(int input) : value(static_cast<double>(input)) {}
    JsonValue(std::string input) : value(std::move(input)) {}
    JsonValue(const char* input) : value(std::string(input)) {}
    JsonValue(Array input) : value(std::move(input)) {}
    JsonValue(Object input) : value(std::move(input)) {}

    bool is_null() const;
    bool is_bool() const;
    bool is_number() const;
    bool is_string() const;
    bool is_array() const;
    bool is_object() const;

    const bool* boolean() const;
    const double* number() const;
    const std::string* string() const;
    const Array* array() const;
    const Object* object() const;
    Array* array();
    Object* object();
};

const JsonValue* json_field(const JsonValue::Object& object, const std::string& name);
bool parse_json(std::string_view text, JsonValue& output, std::string& error);
std::string stringify_json(const JsonValue& value);

}  // namespace autorob
