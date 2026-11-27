#ifndef GCODER_TEST_H
#define GCODER_TEST_H

#include <math.h>
#include <stdio.h>
#include <string.h>

static int test_failures = 0;

#define CHECK(cond) \
    do { if (!(cond)) { \
        fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        test_failures++; } } while (0)

#define CHECK_NEAR(a, b, eps) \
    do { double a_ = (a), b_ = (b); if (!(fabs(a_ - b_) <= (eps))) { \
        fprintf(stderr, "%s:%d: CHECK_NEAR failed: %s = %g, %s = %g\n", \
                __FILE__, __LINE__, #a, a_, #b, b_); \
        test_failures++; } } while (0)

#define CHECK_CONTAINS(haystack, needle) \
    do { if (!strstr((haystack), (needle))) { \
        fprintf(stderr, "%s:%d: CHECK_CONTAINS failed: \"%s\" not in \"%s\"\n", \
                __FILE__, __LINE__, (needle), (haystack)); \
        test_failures++; } } while (0)

#define RUN(fn) \
    do { int before_ = test_failures; fn(); \
        fprintf(stderr, "%s %s\n", test_failures == before_ ? "PASS" : "FAIL", #fn); } while (0)

#define TEST_MAIN_END return test_failures

#endif
