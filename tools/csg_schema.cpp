// csg_schema: writes the graph format as a JSON Schema (to a file, or stdout).
#include <CsgGraph/Schema.hpp>

#include <cstdio>
#include <fstream>

int main(int argc, char** argv) {
    const std::string text = csg::SchemaJson();
    if (argc < 2)
        return std::fwrite(text.data(), 1, text.size(), stdout) == text.size() ? 0 : 1;
    std::ofstream out(argv[1], std::ios::binary);
    out << text;
    out.close();
    return out ? 0 : 1;
}
