#pragma once

// What EvaluatorProcess and the csg_evaluator program say to each other: a header, then so many
// bytes. Both are built from these sources, on one machine: numbers go as they lie in memory.

#include <CsgGraph/EvaluatorProcess.hpp>

#include <cstdint>
#include <string>
#include <string_view>

namespace csg::wire {

struct Header {
    uint32_t magic = 0x31677363; // "csg1": another number when what follows changes
    uint32_t used = 0;           // an answer's: the MB the process has allocated after it
    uint64_t size = 0;
};

// How the program ends when it crashes with its memory all but used up: OpenCASCADE seldom looks
// whether it was given what it asked for.
constexpr int kCrashedAtLimit = 77;

struct Request {
    std::string graph, name;
    TessellationQuality quality;
    uint64_t memoryBytes = 0;
};

std::string Write(const Request& request);
std::string Write(const EvalResult& result);
// False: not all there, or not what Write makes.
bool Read(std::string_view bytes, Request& request);
bool Read(std::string_view bytes, EvalResult& result);

} // namespace csg::wire
