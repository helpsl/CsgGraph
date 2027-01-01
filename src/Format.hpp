#pragma once

// The little of std::format that the library's messages need, written the same. Not std::format itself: its insides are
// templates, which a static library and the program it is linked into both hold, under the same names. The linker keeps
// one of each, and those of different C++ libraries don't go together (a C++23 program with libstdc++ 16 crashed).

#include <concepts>
#include <cstddef>
#include <initializer_list>
#include <string>
#include <string_view>

namespace csg {

// What stands for {}: text, a whole number or a double.
struct FormatArgument {
    enum class Kind { Text, Signed, Unsigned, Double } kind;
    std::string_view text;
    long long whole = 0;
    unsigned long long natural = 0;
    double number = 0;

    template <class T> requires std::convertible_to<const T&, std::string_view>
    FormatArgument(const T& value) : kind(Kind::Text), text(value) {}
    template <std::signed_integral T> requires(!std::same_as<T, char>)
    FormatArgument(T value) : kind(Kind::Signed), whole(value) {}
    template <std::unsigned_integral T> requires(!std::same_as<T, bool> && !std::same_as<T, char>)
    FormatArgument(T value) : kind(Kind::Unsigned), natural(value) {}
    FormatArgument(std::same_as<double> auto value) : kind(Kind::Double), number(value) {}
};

// Checked when compiled: as many places as arguments, each {}, {:g} or {:.6g} (the same), or {:08x}.
template <size_t Count> struct FormatText {
    std::string_view text;
    consteval FormatText(const char* given) : text(given) {
        size_t places = 0;
        for (size_t i = 0; i < text.size(); ++i) {
            if (text[i] == '}')
                throw "a } without its {";
            if (text[i] != '{')
                continue;
            const size_t end = text.find('}', i);
            const std::string_view how = text.substr(i + 1, end - i - 1);
            if (end == text.npos || !(how.empty() || how == ":g" || how == ":.6g" || how == ":08x"))
                throw "not a format known here";
            ++places;
            i = end;
        }
        if (places != Count)
            throw "not as many places as arguments";
    }
};

std::string FormatAll(std::string_view text, std::initializer_list<FormatArgument> arguments);

template <class... T> std::string Format(FormatText<sizeof...(T)> text, const T&... arguments) {
    return FormatAll(text.text, {FormatArgument(arguments)...});
}

} // namespace csg
