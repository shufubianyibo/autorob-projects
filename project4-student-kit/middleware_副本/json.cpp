#include "autorob/json.hpp"

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace autorob {

bool JsonValue::is_null() const { return std::holds_alternative<std::nullptr_t>(value); }
bool JsonValue::is_bool() const { return std::holds_alternative<bool>(value); }
bool JsonValue::is_number() const { return std::holds_alternative<double>(value); }
bool JsonValue::is_string() const { return std::holds_alternative<std::string>(value); }
bool JsonValue::is_array() const { return std::holds_alternative<Array>(value); }
bool JsonValue::is_object() const { return std::holds_alternative<Object>(value); }
const bool* JsonValue::boolean() const { return std::get_if<bool>(&value); }
const double* JsonValue::number() const { return std::get_if<double>(&value); }
const std::string* JsonValue::string() const { return std::get_if<std::string>(&value); }
const JsonValue::Array* JsonValue::array() const { return std::get_if<Array>(&value); }
const JsonValue::Object* JsonValue::object() const { return std::get_if<Object>(&value); }
JsonValue::Array* JsonValue::array() { return std::get_if<Array>(&value); }
JsonValue::Object* JsonValue::object() { return std::get_if<Object>(&value); }

const JsonValue* json_field(const JsonValue::Object& object, const std::string& name) {
    const auto found = object.find(name);
    return found == object.end() ? nullptr : &found->second;
}

namespace {

// 递归下降解析器：根据首字符识别值类型，数组和对象再递归解析子值。
class Parser {
public:
    explicit Parser(std::string_view text) : text_(text) {}

    bool parse(JsonValue& output, std::string& error) {
        skip_whitespace();
        if (!parse_value(output)) {
            error = error_;
            return false;
        }
        skip_whitespace();
        if (position_ != text_.size()) {
            error = "unexpected trailing data";
            return false;
        }
        return true;
    }

private:
    void skip_whitespace() {
        while (position_ < text_.size() && (text_[position_] == ' ' || text_[position_] == '\t' ||
                                            text_[position_] == '\n' || text_[position_] == '\r')) {
            ++position_;
        }
    }

    // 用深度上限防止过深嵌套；RAII 守卫保证所有返回路径都会减少计数。
    bool parse_value(JsonValue& output) {
        if (depth_ >= 128) return fail("JSON nesting exceeds limit");
        struct DepthGuard {
            unsigned& depth;
            explicit DepthGuard(unsigned& value) : depth(value) { ++depth; }
            ~DepthGuard() { --depth; }
        } guard(depth_);
        skip_whitespace();
        if (position_ == text_.size()) return fail("expected JSON value");
        switch (text_[position_]) {
            case 'n': return parse_literal("null", JsonValue(nullptr), output);
            case 't': return parse_literal("true", JsonValue(true), output);
            case 'f': return parse_literal("false", JsonValue(false), output);
            case '"': {
                std::string string;
                if (!parse_string(string)) return false;
                output = JsonValue(std::move(string));
                return true;
            }
            case '[': return parse_array(output);
            case '{': return parse_object(output);
            default: return parse_number(output);
        }
    }

    bool parse_literal(std::string_view literal, JsonValue value, JsonValue& output) {
        if (text_.substr(position_, literal.size()) != literal) return fail("invalid JSON literal");
        position_ += literal.size();
        output = std::move(value);
        return true;
    }

    bool parse_string(std::string& output) {
        if (text_[position_++] != '"') return fail("expected string");
        while (position_ < text_.size()) {
            const unsigned char character = static_cast<unsigned char>(text_[position_++]);
            if (character == '"') return true;
            if (character < 0x20) return fail("control character in string");
            if (character != '\\') {
                output.push_back(static_cast<char>(character));
                if (character >= 0x80) {
                    unsigned codepoint = 0, remaining = 0, minimum = 0;
                    if (character >= 0xc2 && character <= 0xdf) {
                        codepoint = character & 0x1f; remaining = 1; minimum = 0x80;
                    } else if (character >= 0xe0 && character <= 0xef) {
                        codepoint = character & 0x0f; remaining = 2; minimum = 0x800;
                    } else if (character >= 0xf0 && character <= 0xf4) {
                        codepoint = character & 7; remaining = 3; minimum = 0x10000;
                    } else return fail("invalid UTF-8");
                    while (remaining--) {
                        if (position_ == text_.size()) return fail("truncated UTF-8");
                        const auto next = static_cast<unsigned char>(text_[position_++]);
                        if ((next & 0xc0) != 0x80) return fail("invalid UTF-8 continuation");
                        codepoint = (codepoint << 6) | (next & 0x3f);
                        output.push_back(static_cast<char>(next));
                    }
                    if (codepoint < minimum || codepoint > 0x10ffff ||
                        (codepoint >= 0xd800 && codepoint <= 0xdfff)) return fail("invalid UTF-8 codepoint");
                }
                continue;
            }
            if (position_ == text_.size()) return fail("unterminated escape");
            const char escape = text_[position_++];
            switch (escape) {
                case '"': output.push_back('"'); break;
                case '\\': output.push_back('\\'); break;
                case '/': output.push_back('/'); break;
                case 'b': output.push_back('\b'); break;
                case 'f': output.push_back('\f'); break;
                case 'n': output.push_back('\n'); break;
                case 'r': output.push_back('\r'); break;
                case 't': output.push_back('\t'); break;
                case 'u': {
                    unsigned codepoint = 0;
                    if (!parse_hex_codepoint(codepoint)) return false;
                    if (codepoint >= 0xd800 && codepoint <= 0xdbff) {
                        if (position_ + 2 > text_.size() || text_[position_] != '\\' ||
                            text_[position_ + 1] != 'u') return fail("unpaired high surrogate");
                        position_ += 2;
                        unsigned low = 0;
                        if (!parse_hex_codepoint(low)) return false;
                        if (low < 0xdc00 || low > 0xdfff) return fail("invalid low surrogate");
                        codepoint = 0x10000 + ((codepoint - 0xd800) << 10) + (low - 0xdc00);
                    } else if (codepoint >= 0xdc00 && codepoint <= 0xdfff) {
                        return fail("unpaired low surrogate");
                    }
                    append_utf8(output, codepoint);
                    break;
                }
                default: return fail("invalid string escape");
            }
        }
        return fail("unterminated string");
    }

    bool parse_array(JsonValue& output) {
        ++position_;
        JsonValue::Array values;
        skip_whitespace();
        if (position_ < text_.size() && text_[position_] == ']') {
            ++position_;
            output = JsonValue(std::move(values));
            return true;
        }
        while (true) {
            JsonValue value;
            if (!parse_value(value)) return false;
            values.push_back(std::move(value));
            skip_whitespace();
            if (position_ == text_.size()) return fail("unterminated array");
            if (text_[position_] == ']') {
                ++position_;
                output = JsonValue(std::move(values));
                return true;
            }
            if (text_[position_++] != ',') return fail("expected comma in array");
        }
    }

    bool parse_object(JsonValue& output) {
        ++position_;
        JsonValue::Object values;
        skip_whitespace();
        if (position_ < text_.size() && text_[position_] == '}') {
            ++position_;
            output = JsonValue(std::move(values));
            return true;
        }
        while (true) {
            skip_whitespace();
            if (position_ == text_.size() || text_[position_] != '"') return fail("expected object key");
            std::string key;
            if (!parse_string(key)) return false;
            skip_whitespace();
            if (position_ == text_.size() || text_[position_++] != ':') return fail("expected colon");
            JsonValue value;
            if (!parse_value(value)) return false;
            values[std::move(key)] = std::move(value);
            skip_whitespace();
            if (position_ == text_.size()) return fail("unterminated object");
            if (text_[position_] == '}') {
                ++position_;
                output = JsonValue(std::move(values));
                return true;
            }
            if (text_[position_++] != ',') return fail("expected comma in object");
        }
    }

    // 先检查 JSON 数字语法，再转 double；保留原始字面量供 ID 无损转发。
    bool parse_number(JsonValue& output) {
        const std::size_t begin = position_;
        if (position_ < text_.size() && text_[position_] == '-') ++position_;
        if (position_ == text_.size()) return fail("invalid number");
        if (text_[position_] == '0') ++position_;
        else {
            if (text_[position_] < '1' || text_[position_] > '9') return fail("invalid number");
            while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') ++position_;
        }
        if (position_ < text_.size() && text_[position_] == '.') {
            ++position_;
            const std::size_t fraction = position_;
            while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') ++position_;
            if (fraction == position_) return fail("invalid fraction");
        }
        if (position_ < text_.size() && (text_[position_] == 'e' || text_[position_] == 'E')) {
            ++position_;
            if (position_ < text_.size() && (text_[position_] == '+' || text_[position_] == '-')) ++position_;
            const std::size_t exponent = position_;
            while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') ++position_;
            if (exponent == position_) return fail("invalid exponent");
        }
        const std::string number(text_.substr(begin, position_ - begin));
        char* end = nullptr;
        const double parsed = std::strtod(number.c_str(), &end);
        if (end == nullptr || *end != '\0' || !std::isfinite(parsed)) return fail("invalid finite number");
        output = JsonValue(parsed);
        output.number_literal = number;
        return true;
    }

    bool parse_hex_codepoint(unsigned& codepoint) {
        codepoint = 0;
        for (int index = 0; index < 4; ++index) {
            if (position_ == text_.size()) return fail("short unicode escape");
            const char digit = text_[position_++];
            codepoint <<= 4;
            if (digit >= '0' && digit <= '9') codepoint += digit - '0';
            else if (digit >= 'a' && digit <= 'f') codepoint += digit - 'a' + 10;
            else if (digit >= 'A' && digit <= 'F') codepoint += digit - 'A' + 10;
            else return fail("invalid unicode escape");
        }
        return true;
    }

    static void append_utf8(std::string& output, unsigned codepoint) {
        if (codepoint < 0x80) output.push_back(static_cast<char>(codepoint));
        else if (codepoint < 0x800) {
            output.push_back(static_cast<char>(0xc0 | (codepoint >> 6)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3f)));
        } else if (codepoint < 0x10000) {
            output.push_back(static_cast<char>(0xe0 | (codepoint >> 12)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3f)));
        } else {
            output.push_back(static_cast<char>(0xf0 | (codepoint >> 18)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 12) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | (codepoint & 0x3f)));
        }
    }

    bool fail(const char* message) {
        error_ = message;
        return false;
    }

    std::string_view text_;
    std::size_t position_{0};
    unsigned depth_{0};
    std::string error_;
};

void append_escaped(std::string& output, const std::string& value) {
    output.push_back('"');
    static constexpr char hex[] = "0123456789abcdef";
    for (const unsigned char character : value) {
        switch (character) {
            case '"': output += "\\\""; break;
            case '\\': output += "\\\\"; break;
            case '\b': output += "\\b"; break;
            case '\f': output += "\\f"; break;
            case '\n': output += "\\n"; break;
            case '\r': output += "\\r"; break;
            case '\t': output += "\\t"; break;
            default:
                if (character < 0x20) {
                    output += "\\u00";
                    output.push_back(hex[character >> 4]);
                    output.push_back(hex[character & 0x0f]);
                } else output.push_back(static_cast<char>(character));
        }
    }
    output.push_back('"');
}

// 按类型递归序列化；解析得到的数字优先用原始字面量，计算结果用 double。
void append_json(std::string& output, const JsonValue& value) {
    if (value.is_null()) output += "null";
    else if (const bool* boolean = value.boolean()) output += *boolean ? "true" : "false";
    else if (const double* number = value.number()) {
        if (!value.number_literal.empty()) { output += value.number_literal; return; }
        char buffer[64];
        const auto [end, error] = std::to_chars(std::begin(buffer), std::end(buffer), *number,
                                                std::chars_format::general);
        if (error == std::errc()) {
            // General to_chars emits the shortest representation that parses
            // back to the unchanged double (for example, 3.7 rather than its
            // full binary expansion 3.7000000000000002).
            output.append(buffer, end);
        } else {
            output += "0";
        }
    } else if (const std::string* string = value.string()) append_escaped(output, *string);
    else if (const JsonValue::Array* array = value.array()) {
        output.push_back('[');
        for (std::size_t index = 0; index < array->size(); ++index) {
            if (index != 0) output.push_back(',');
            append_json(output, (*array)[index]);
        }
        output.push_back(']');
    } else if (const JsonValue::Object* object = value.object()) {
        output.push_back('{');
        bool first = true;
        for (const auto& [key, child] : *object) {
            if (!first) output.push_back(',');
            first = false;
            append_escaped(output, key);
            output.push_back(':');
            append_json(output, child);
        }
        output.push_back('}');
    }
}

}  // namespace

bool parse_json(std::string_view text, JsonValue& output, std::string& error) {
    return Parser(text).parse(output, error);
}

std::string stringify_json(const JsonValue& value) {
    std::string output;
    append_json(output, value);
    return output;
}

}  // namespace autorob
