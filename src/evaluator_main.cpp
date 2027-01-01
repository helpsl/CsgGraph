// csg_evaluator: evaluates graphs for an EvaluatorProcess, which starts it. One after another from
// its stdin, a socket, until that is closed.

#include "Format.hpp"
#include "Wire.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <poll.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace {

bool Receive(void* data, size_t size) {
    for (char* at = static_cast<char*>(data); size;) {
        const ssize_t n = recv(0, at, size, 0);
        if (n == 0 || (n < 0 && errno != EINTR))
            return false;
        if (n > 0)
            at += n, size -= size_t(n);
    }
    return true;
}
bool Send(const void* data, size_t size) {
    for (const char* at = static_cast<const char*>(data); size;) {
        const ssize_t n = send(0, at, size, MSG_NOSIGNAL);
        if (n < 0 && errno != EINTR)
            return false;
        if (n > 0)
            at += n, size -= size_t(n);
    }
    return true;
}

// What counts for the limit: the memory it has asked for, not the libraries' own.
void LimitMemory(uint64_t bytes) {
    rlimit limit{};
    getrlimit(RLIMIT_DATA, &limit);
    limit.rlim_cur = bytes ? std::min<rlim_t>(bytes, limit.rlim_max) : limit.rlim_max;
    setrlimit(RLIMIT_DATA, &limit);
}
// A crash: with over three quarters of the limit used, for want of memory. Else it ends as it would have.
void Crashed(int signal) {
    rlimit limit{};
    getrlimit(RLIMIT_DATA, &limit);
    if (limit.rlim_cur != RLIM_INFINITY &&
        mmap(nullptr, limit.rlim_cur / 4, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0) == MAP_FAILED)
        _exit(csg::wire::kCrashedAtLimit);
    raise(signal); // (SA_RESETHAND: the system's own way)
}
void WatchForCrashes() {
    static char stack[64 << 10]; // (its own: a crash may be a full stack's)
    stack_t own{};
    own.ss_sp = stack;
    own.ss_size = sizeof stack;
    sigaltstack(&own, nullptr);
    struct sigaction action{};
    action.sa_handler = Crashed;
    action.sa_flags = SA_ONSTACK | SA_RESETHAND | SA_NODEFER;
    for (int signal : {SIGSEGV, SIGBUS, SIGABRT, SIGFPE, SIGILL})
        sigaction(signal, &action, nullptr);
}
uint32_t UsedMegabytes() {
    unsigned long pages[6] = {};
    if (std::FILE* f = std::fopen("/proc/self/statm", "r")) {
        if (std::fscanf(f, "%lu %lu %lu %lu %lu %lu", &pages[0], &pages[1], &pages[2], &pages[3], &pages[4], &pages[5]) != 6)
            pages[5] = 0;
        std::fclose(f);
    }
    return uint32_t(pages[5] * uint64_t(sysconf(_SC_PAGESIZE)) >> 20);
}

} // namespace

int main() {
    if (sockaddr_storage address; [&] { socklen_t size = sizeof address; return getsockname(0, reinterpret_cast<sockaddr*>(&address), &size); }() != 0) {
        std::fprintf(stderr, "csg_evaluator is started by a program that uses CsgGraph (csg::EvaluatorProcess)\n");
        return 2;
    }
    WatchForCrashes();
    // Whoever started it may end in the middle of a graph: then so does this.
    std::thread([] {
        for (;;) {
            pollfd end{0, 0, 0};
            if (poll(&end, 1, -1) > 0)
                _exit(0);
        }
    }).detach();

    for (csg::wire::Header header; Receive(&header, sizeof header);) {
        if (header.magic != csg::wire::Header{}.magic)
            return 3;
        std::string answer;
        {
            csg::wire::Request request;
            {
                std::string bytes(header.size, '\0');
                if (!Receive(bytes.data(), bytes.size()) || !csg::wire::Read(bytes, request))
                    return 3;
            }
            LimitMemory(request.memoryBytes);
            csg::EvalResult result = csg::EvaluateJson(request.graph, request.name, request.quality);
            LimitMemory(0); // (the answer is no part of what the graph took)
            if (request.memoryBytes)
                for (std::string& e : result.errors)
                    if (e.find(csg::kOutOfMemory) != std::string::npos)
                        e += csg::Format(" (its limit is {:g} GB)", double(request.memoryBytes) / double(1u << 30));
            answer = csg::wire::Write(result);
        }
        header.used = UsedMegabytes();
        header.size = answer.size();
        if (!Send(&header, sizeof header) || !Send(answer.data(), answer.size()))
            break;
    }
    _exit(0); // (the thread is still waiting)
}
