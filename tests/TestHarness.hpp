#pragma once

// A deliberately tiny check harness: these tests run in any host's CI without
// pulling in a test framework.

#include <cstdio>

inline int g_failures = 0;

#define CHECK(cond)                                                                          \
  do {                                                                                        \
    if (!(cond)) {                                                                            \
      std::fprintf(stderr, "CHECK FAILED: %s (%s:%d)\n", #cond, __FILE__, __LINE__);          \
      ++g_failures;                                                                           \
    }                                                                                         \
  } while (0)

inline int Finish(const char* name) {
  if (g_failures == 0) {
    std::printf("%s: all checks passed\n", name);
    return 0;
  }
  std::fprintf(stderr, "%s: %d check(s) failed\n", name, g_failures);
  return 1;
}
