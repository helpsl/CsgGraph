// An evaluator that takes a graph and crashes, as OpenCASCADE does on some.
#include <csignal>
#include <unistd.h>

int main() {
    char first;
    if (read(0, &first, 1) == 1)
        std::raise(SIGSEGV);
}
