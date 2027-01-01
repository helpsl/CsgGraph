// package_test LIBRARY GRAPH EVALUATOR: loads the library and has it evaluate the graph.
#include <dlfcn.h>

#include <cstdio>

int main(int argc, char** argv)
{
    if (argc != 4)
        return 2;
    void* library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
    auto* probe = library ? reinterpret_cast<unsigned (*)(const char*, const char*)>(dlsym(library, "probe")) : nullptr;
    if (!probe) {
        std::fprintf(stderr, "%s\n", dlerror());
        return 1;
    }
    return probe(argv[2], argv[3]) > 0 ? 0 : 1;
}
