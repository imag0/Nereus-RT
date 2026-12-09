#pragma once
/**
 * Minimal, self-contained C++20 JSON parser & serializer for NEREUS RT.
 * Zero external dependencies; clean portability across QNX 8.0 q++, Linux g++, MinGW g++.
 */
#include <cstdint>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

namespace nereus_rt::json {

struct Value;
using Array = std::vector<Value>;
using Object = std::unordered_map<std::string, Value>;

struct Value {
    using Storage = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;
    Storage data;

    Value() : data(nullptr) {}
    Value(std::nullptr_t) : data(nullptr) {}
    Value(bool b) : data(b) {}
    Value(int i) : data(static_cast<double>(i)) {}
    Value(uint32_t i) : data(static_cast<double>(i)) {}
    Value(uint64_t i) : data(static_cast<double>(i)) {}
    Value(double d) : data(d) {}
    Value(const char* s) : data(std::string(s ? s : "")) {}
    Value(std::string s) : data(std::move(s)) {}
    Value(Array a) : data(std::move(a)) {}
    Value(Object o) : data(std::move(o)) {}

    bool is_null() const;
    bool is_bool() const;
    bool is_number() const;
    bool is_string() const;
    bool is_array() const;
    bool is_object() const;

    double as_double(double def = 0.0) const;
    int as_int(int def = 0) const;
    bool as_bool(bool def = false) const;
    const std::string& as_string() const;
    const Array& as_array() const;
    const Object& as_object() const;

    const Value& get(const std::string& key) const;
    bool contains(const std::string& key) const;
};

std::vector<double> to_double_vec(const Value& v);
std::vector<double> to_double_vec_nan(const Value& v);
std::vector<float> to_float_vec(const Value& v);

Value parse(const std::string& text);
std::string dump(const Value& v);

}  // namespace nereus_rt::json
