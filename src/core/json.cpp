#include "nereus_rt/json.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace nereus_rt::json {

bool Value::is_null() const { return std::holds_alternative<std::nullptr_t>(data); }
bool Value::is_bool() const { return std::holds_alternative<bool>(data); }
bool Value::is_number() const { return std::holds_alternative<double>(data); }
bool Value::is_string() const { return std::holds_alternative<std::string>(data); }
bool Value::is_array() const { return std::holds_alternative<Array>(data); }
bool Value::is_object() const { return std::holds_alternative<Object>(data); }

double Value::as_double(double def) const {
    if (auto p = std::get_if<double>(&data)) return *p;
    if (auto b = std::get_if<bool>(&data)) return *b ? 1.0 : 0.0;
    return def;
}

int Value::as_int(int def) const {
    return static_cast<int>(std::llround(as_double(static_cast<double>(def))));
}

bool Value::as_bool(bool def) const {
    if (auto b = std::get_if<bool>(&data)) return *b;
    if (auto d = std::get_if<double>(&data)) return *d != 0.0;
    return def;
}

const std::string& Value::as_string() const {
    static const std::string empty;
    if (auto s = std::get_if<std::string>(&data)) return *s;
    return empty;
}

const Array& Value::as_array() const {
    static const Array empty;
    if (auto a = std::get_if<Array>(&data)) return *a;
    return empty;
}

const Object& Value::as_object() const {
    static const Object empty;
    if (auto o = std::get_if<Object>(&data)) return *o;
    return empty;
}

const Value& Value::get(const std::string& key) const {
    static const Value null_v;
    auto* o = std::get_if<Object>(&data);
    if (!o) return null_v;
    auto it = o->find(key);
    return (it != o->end()) ? it->second : null_v;
}

bool Value::contains(const std::string& key) const {
    auto* o = std::get_if<Object>(&data);
    return o && o->find(key) != o->end();
}

std::vector<double> to_double_vec(const Value& v) {
    const auto& arr = v.as_array();
    std::vector<double> out;
    out.reserve(arr.size());
    for (const auto& x : arr) out.push_back(x.as_double());
    return out;
}

std::vector<double> to_double_vec_nan(const Value& v) {
    const auto& arr = v.as_array();
    std::vector<double> out;
    out.reserve(arr.size());
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    for (const auto& x : arr) out.push_back(x.is_null() ? qnan : x.as_double(qnan));
    return out;
}

std::vector<float> to_float_vec(const Value& v) {
    const auto& arr = v.as_array();
    std::vector<float> out;
    out.reserve(arr.size());
    for (const auto& x : arr) out.push_back(static_cast<float>(x.as_double()));
    return out;
}

namespace {

class Parser {
public:
    explicit Parser(const std::string& s) : s_(s), pos_(0) {}

    Value parse_root() {
        skip_ws();
        Value v = parse_value();
        skip_ws();
        return v;
    }

private:
    const std::string& s_;
    size_t pos_;

    void skip_ws() {
        while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) {
            ++pos_;
        }
    }

    char peek() const { return (pos_ < s_.size()) ? s_[pos_] : '\0'; }
    char getc() { return (pos_ < s_.size()) ? s_[pos_++] : '\0'; }

    Value parse_value() {
        skip_ws();
        char c = peek();
        if (c == 'n') {
            if (s_.compare(pos_, 4, "null") == 0) { pos_ += 4; return Value(nullptr); }
            throw std::runtime_error("JSON: invalid null");
        }
        if (c == 't') {
            if (s_.compare(pos_, 4, "true") == 0) { pos_ += 4; return Value(true); }
            throw std::runtime_error("JSON: invalid true");
        }
        if (c == 'f') {
            if (s_.compare(pos_, 5, "false") == 0) { pos_ += 5; return Value(false); }
            throw std::runtime_error("JSON: invalid false");
        }
        if (c == '"') return Value(parse_string());
        if (c == '[') return parse_array();
        if (c == '{') return parse_object();
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return Value(parse_number());
        throw std::runtime_error("JSON: unexpected character");
    }

    std::string parse_string() {
        if (getc() != '"') throw std::runtime_error("JSON: expected '\"'");
        std::string out;
        while (pos_ < s_.size()) {
            char c = getc();
            if (c == '"') return out;
            if (c == '\\') {
                char e = getc();
                switch (e) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > s_.size()) throw std::runtime_error("JSON: bad \\u escape");
                        unsigned int cp = std::strtoul(s_.substr(pos_, 4).c_str(), nullptr, 16);
                        pos_ += 4;
                        if (cp < 0x80) out.push_back(static_cast<char>(cp));
                        else if (cp < 0x800) {
                            out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
                            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                        } else {
                            out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
                            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
                            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                        }
                        break;
                    }
                    default: out.push_back(e); break;
                }
            } else {
                out.push_back(c);
            }
        }
        throw std::runtime_error("JSON: unterminated string");
    }

    double parse_number() {
        const char* start = s_.c_str() + pos_;
        char* end = nullptr;
        double val = std::strtod(start, &end);
        if (end == start) throw std::runtime_error("JSON: bad number");
        pos_ += static_cast<size_t>(end - start);
        return val;
    }

    Value parse_array() {
        getc();  // '['
        Array arr;
        skip_ws();
        if (peek() == ']') { getc(); return Value(std::move(arr)); }
        while (true) {
            arr.push_back(parse_value());
            skip_ws();
            char c = getc();
            if (c == ']') break;
            if (c != ',') throw std::runtime_error("JSON: expected ',' or ']'");
        }
        return Value(std::move(arr));
    }

    Value parse_object() {
        getc();  // '{'
        Object obj;
        skip_ws();
        if (peek() == '}') { getc(); return Value(std::move(obj)); }
        while (true) {
            skip_ws();
            std::string k = parse_string();
            skip_ws();
            if (getc() != ':') throw std::runtime_error("JSON: expected ':'");
            obj.emplace(std::move(k), parse_value());
            skip_ws();
            char c = getc();
            if (c == '}') break;
            if (c != ',') throw std::runtime_error("JSON: expected ',' or '}'");
        }
        return Value(std::move(obj));
    }
};

void escape_str(std::ostringstream& os, const std::string& s) {
    os << '"';
    for (unsigned char c : s) {
        switch (c) {
            case '"': os << "\\\""; break;
            case '\\': os << "\\\\"; break;
            case '\b': os << "\\b"; break;
            case '\f': os << "\\f"; break;
            case '\n': os << "\\n"; break;
            case '\r': os << "\\r"; break;
            case '\t': os << "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    os << buf;
                } else {
                    os << static_cast<char>(c);
                }
        }
    }
    os << '"';
}

void dump_val(std::ostringstream& os, const Value& v) {
    if (v.is_null()) os << "null";
    else if (v.is_bool()) os << (v.as_bool() ? "true" : "false");
    else if (v.is_number()) {
        double d = v.as_double();
        if (!std::isfinite(d)) os << "null";
        else os << std::setprecision(10) << d;
    } else if (v.is_string()) {
        escape_str(os, v.as_string());
    } else if (v.is_array()) {
        os << '[';
        const auto& arr = v.as_array();
        for (size_t i = 0; i < arr.size(); ++i) {
            if (i) os << ',';
            dump_val(os, arr[i]);
        }
        os << ']';
    } else if (v.is_object()) {
        os << '{';
        const auto& obj = v.as_object();
        bool first = true;
        for (const auto& kv : obj) {
            if (!first) os << ',';
            first = false;
            escape_str(os, kv.first);
            os << ':';
            dump_val(os, kv.second);
        }
        os << '}';
    }
}

}  // namespace

Value parse(const std::string& text) {
    Parser p(text);
    return p.parse_root();
}

std::string dump(const Value& v) {
    std::ostringstream os;
    dump_val(os, v);
    return os.str();
}

}  // namespace nereus_rt::json
