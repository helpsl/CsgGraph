#pragma once

// A flat, ordered set of a node's parameters (Document::flatten's NodeView).
// Small on purpose: a host converts it to its own property type at that
// boundary.

#include <algorithm>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace csg {

class Params {
public:
    enum class Kind : uint8_t { String, Number, Bool, NumberArray };

    struct Param {
        std::string key;
        Kind kind = Kind::String;
        std::string text;            // Kind::String
        double number = 0.0;         // Kind::Number
        bool flag = false;           // Kind::Bool
        std::vector<double> numbers; // Kind::NumberArray
    };

    void setString(std::string_view key, std::string_view value) {
        Param& p = slot(key);
        p.kind = Kind::String;
        p.text.assign(value);
    }

    void setNumber(std::string_view key, double value) {
        Param& p = slot(key);
        p.kind = Kind::Number;
        p.number = value;
    }

    void setBool(std::string_view key, bool value) {
        Param& p = slot(key);
        p.kind = Kind::Bool;
        p.flag = value;
    }

    void setNumberArray(std::string_view key, std::span<const double> values) {
        Param& p = slot(key);
        p.kind = Kind::NumberArray;
        p.numbers.assign(values.begin(), values.end());
    }

    const Param* find(std::string_view key) const {
        auto it = std::find_if(m_params.begin(), m_params.end(), [&](const Param& p) { return p.key == key; });
        return it == m_params.end() ? nullptr : &*it;
    }

    std::span<const Param> all() const { return m_params; }
    size_t size() const { return m_params.size(); }
    bool empty() const { return m_params.empty(); }
    void clear() { m_params.clear(); }

private:
    Param& slot(std::string_view key) {
        auto it = std::find_if(m_params.begin(), m_params.end(), [&](const Param& p) { return p.key == key; });
        if (it != m_params.end())
            return *it;
        m_params.push_back(Param{std::string(key)});
        return m_params.back();
    }

    std::vector<Param> m_params;
};

} // namespace csg
