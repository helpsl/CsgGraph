#include "Format.hpp"

#include <charconv>

namespace csg {

std::string FormatAll(std::string_view text, std::initializer_list<FormatArgument> arguments) {
    std::string out;
    auto argument = arguments.begin();
    for (size_t at = 0;;) {
        const size_t open = text.find('{', at);
        out += text.substr(at, open - at);
        if (open == text.npos)
            return out;
        at = text.find('}', open) + 1;
        const bool plain = at == open + 2, hex = text[at - 2] == 'x';

        const FormatArgument& a = *argument++;
        char digits[64];
        std::to_chars_result end{digits, {}};
        switch (a.kind) {
        case FormatArgument::Kind::Text: out += a.text; continue;
        case FormatArgument::Kind::Signed: end = std::to_chars(digits, digits + sizeof digits, a.whole); break;
        case FormatArgument::Kind::Unsigned:
            end = std::to_chars(digits, digits + sizeof digits, a.natural, hex ? 16 : 10);
            if (hex && end.ptr < digits + 8)
                out.append(size_t(digits + 8 - end.ptr), '0');
            break;
        case FormatArgument::Kind::Double:
            end = plain ? std::to_chars(digits, digits + sizeof digits, a.number)
                        : std::to_chars(digits, digits + sizeof digits, a.number, std::chars_format::general, 6);
            break;
        }
        out.append(digits, end.ptr);
    }
}

} // namespace csg
