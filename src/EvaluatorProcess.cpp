#include <CsgGraph/EvaluatorProcess.hpp>

#include "Wire.hpp"

#include <algorithm>
#include <chrono>
#include <format>

#if defined(__linux__)
#include <cerrno>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;
#endif

namespace csg {

EvaluatorProcess::EvaluatorProcess(std::filesystem::path program, EvaluatorLimits given)
    : limits(given), m_program(std::move(program)) {}

#if defined(__linux__)

EvaluatorProcess::~EvaluatorProcess() { stop(); }

bool EvaluatorProcess::start(std::string& error) {
    int ends[2];
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, ends) != 0) {
        error = std::strerror(errno);
        return false;
    }
    // Its end is its stdin; what it or OpenCASCADE prints goes where this process's output does.
    posix_spawn_file_actions_t files;
    posix_spawn_file_actions_init(&files);
    posix_spawn_file_actions_adddup2(&files, ends[1], 0);
    std::string program = m_program.string();
    char* arguments[] = {program.data(), nullptr};
    pid_t process = -1;
    const int failed = posix_spawnp(&process, program.c_str(), &files, nullptr, arguments, environ);
    posix_spawn_file_actions_destroy(&files);
    close(ends[1]);
    if (failed) {
        close(ends[0]);
        error = std::strerror(failed);
        return false;
    }
    m_socket = ends[0];
    m_process = process;
    return true;
}

std::string EvaluatorProcess::stop() {
    if (m_socket >= 0)
        close(m_socket);
    m_socket = -1;
    if (m_process < 0)
        return {};
    // (it may be ending by itself, and how is what is asked)
    int status = 0;
    pid_t ended = 0;
    for (int i = 0; i < 20 && (ended = waitpid(m_process, &status, WNOHANG)) == 0; ++i)
        usleep(1000);
    if (ended == 0) {
        kill(m_process, SIGKILL);
        while ((ended = waitpid(m_process, &status, 0)) < 0 && errno == EINTR) {
        }
    }
    m_process = -1;
    if (ended > 0 && WIFSIGNALED(status))
        return strsignal(WTERMSIG(status));
    if (ended > 0 && WEXITSTATUS(status) == wire::kCrashedAtLimit)
        return std::format("{} (its limit is {:g} GB)", kOutOfMemory, double(limits.memoryBytes) / double(1u << 30));
    return ended > 0 ? std::format("it ended with {}", WEXITSTATUS(status)) : "it ended";
}

EvalResult EvaluatorProcess::evaluate(std::string_view graphJson, const std::string& sourceName,
                                      TessellationQuality quality) {
    using Clock = std::chrono::steady_clock;
    m_cancelled = false;
    const auto began = Clock::now();
    const auto failed = [&](const std::string& why) {
        EvalResult result;
        result.errors.push_back(std::format("{}: {}", sourceName, why));
        result.evalMs = std::chrono::duration<double, std::milli>(Clock::now() - began).count();
        return result;
    };

    // One that has ended since the last graph is no fault of this one's.
    if (m_process >= 0) {
        pollfd end{m_socket, POLLIN, 0};
        if (poll(&end, 1, 0) != 0)
            stop();
    }
    if (std::string error; m_process < 0 && !start(error))
        return failed(std::format("the evaluator {} did not start: {}", m_program.string(), error));

    // Everything below waits here: for the socket, the time limit or cancel().
    std::string why;
    const auto wait = [&](short events) {
        for (;;) {
            const double left = limits.seconds - std::chrono::duration<double>(Clock::now() - began).count();
            if (m_cancelled)
                why = "cancelled";
            else if (limits.seconds > 0 && left <= 0)
                why = std::format("stopped after {:g} s, its time limit", limits.seconds);
            if (!why.empty())
                return false;
            pollfd end{m_socket, events, 0};
            const int ready = poll(&end, 1, limits.seconds > 0 ? std::clamp(int(left * 1000) + 1, 1, 50) : 50);
            if (ready > 0)
                return true;
            if (ready < 0 && errno != EINTR)
                return false;
        }
    };
    const auto send = [&](const void* data, size_t size) {
        for (const char* at = static_cast<const char*>(data); size;) {
            if (!wait(POLLOUT))
                return false;
            const ssize_t n = ::send(m_socket, at, size, MSG_NOSIGNAL | MSG_DONTWAIT);
            if (n < 0 && errno != EAGAIN && errno != EINTR)
                return false;
            if (n > 0)
                at += n, size -= size_t(n);
        }
        return true;
    };
    const auto receive = [&](void* data, size_t size) {
        for (char* at = static_cast<char*>(data); size;) {
            if (!wait(POLLIN))
                return false;
            const ssize_t n = recv(m_socket, at, size, MSG_DONTWAIT);
            if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR))
                return false;
            if (n > 0)
                at += n, size -= size_t(n);
        }
        return true;
    };

    const std::string request = wire::Write(wire::Request{std::string(graphJson), sourceName, quality, limits.memoryBytes});
    wire::Header header;
    header.size = request.size();
    EvalResult result;
    try {
        if (send(&header, sizeof header) && send(request.data(), request.size()) && receive(&header, sizeof header)) {
            if (header.magic != wire::Header{}.magic) {
                why = std::format("{} is not this library's evaluator", m_program.string());
            } else {
                std::string answer(header.size, '\0');
                if (receive(answer.data(), answer.size())) {
                    if (wire::Read(answer, result)) {
                        // What it still holds counts for the next graph: a new one, when that is a good part of the limit.
                        if (limits.memoryBytes && uint64_t(header.used) << 20 > limits.memoryBytes / 4)
                            stop();
                        return result;
                    }
                    why = "the evaluator's answer can't be read";
                }
            }
        }
    } catch (const std::exception& e) { // (no memory for the answer here)
        why = std::format("the evaluator's answer can't be taken: {}", e.what());
    }
    const std::string end = stop();
    return failed(why.empty() ? std::format("the evaluator crashed: {}", end) : why);
}

#else

EvaluatorProcess::~EvaluatorProcess() = default;
bool EvaluatorProcess::start(std::string&) { return true; }
std::string EvaluatorProcess::stop() { return {}; }
EvalResult EvaluatorProcess::evaluate(std::string_view graphJson, const std::string& sourceName,
                                      TessellationQuality quality) {
    return EvaluateJson(graphJson, sourceName, quality);
}

#endif

} // namespace csg
