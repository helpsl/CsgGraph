#pragma once

// Evaluation in a process of its own, for a host that must outlive any graph: OpenCASCADE can
// crash on one, never end, or take all the memory there is. Then that process is stopped, the
// graph comes back as failed with the reason, and the next one gets a new process.
//
//   csg::EvaluatorProcess evaluator("csg_evaluator");       // the program built with the library
//   csg::EvalResult r = evaluator.evaluate(graph, "part");  // as EvaluateJson, and its results the same
//
// One object is one process, started when it is first needed and kept: have one for each worker thread.
// Linux only so far: elsewhere it evaluates in this process, without limits (kSeparate says which).

#include <CsgGraph/Evaluate.hpp>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

namespace csg {

struct EvaluatorLimits {
    double seconds = 120.0;                      // for one graph; 0: none
    uint64_t memoryBytes = uint64_t(4) << 30;    // what the process may allocate; 0: any
};

class EvaluatorProcess {
public:
#if defined(__linux__)
    static constexpr bool kSeparate = true;
#else
    static constexpr bool kSeparate = false;
#endif

    explicit EvaluatorProcess(std::filesystem::path program, EvaluatorLimits limits = {});
    ~EvaluatorProcess();
    EvaluatorProcess(const EvaluatorProcess&) = delete;
    EvaluatorProcess& operator=(const EvaluatorProcess&) = delete;

    // One at a time. Never throws for what the graph or the process does.
    EvalResult evaluate(std::string_view graphJson, const std::string& sourceName,
                        TessellationQuality quality = TessellationQuality::Fine());

    // From any thread: ends the evaluation that is running, which comes back as failed. Without one, nothing.
    void cancel() { m_cancelled = true; }

    EvaluatorLimits limits; // for the next evaluation

private:
    bool start(std::string& error);
    std::string stop(); // how it ended

    std::filesystem::path m_program;
    std::atomic<bool> m_cancelled = false;
    int m_socket = -1;
    int m_process = -1;
};

} // namespace csg
