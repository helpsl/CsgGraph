// The library's own Format writes what std::format does.

#include "TestHarness.hpp"

#include "Format.hpp"

#include <cstdint>
#include <format>
#include <limits>

int main() {
    using csg::Format;
    const std::string name = "part";
    CHECK(Format("nothing") == "nothing" && Format("{}", "") == "");
    CHECK(Format("{}: {} (at {})", name, "what", std::string_view("/operation")) == "part: what (at /operation)");
    CHECK(Format("{}{}", -7, size_t(12)) == "-712");
    CHECK(Format("{}", std::numeric_limits<int64_t>::min()) == std::format("{}", std::numeric_limits<int64_t>::min()));
    CHECK(Format("{}", std::numeric_limits<uint64_t>::max()) == std::format("{}", std::numeric_limits<uint64_t>::max()));
    for (const uint32_t v : {0u, 0xfu, 0x123abcu, 0xffffffffu})
        CHECK(Format("{:08x}", v) == std::format("{:08x}", v));
    for (const double v : {0.0, -0.0, 1.0, 14.0, 0.1, 1.0 / 3, -2.5e-7, 1e5, 1e6, 1234567.0, 1e16, 1e22, 1e-300, 1.7976931348623157e308,
                           0.25, 120.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        CHECK(Format("{} {:g} {:.6g}", v, v, v) == std::format("{} {:g} {:.6g}", v, v, v));
    return Finish("CsgGraphFormatTest");
}
