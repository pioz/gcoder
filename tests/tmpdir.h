#ifndef GCODER_TEST_TMPDIR_H
#define GCODER_TEST_TMPDIR_H

/* Temporary directories for the tests, on POSIX systems and on Windows (MinGW). */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifdef _WIN32
#include <direct.h>
#include <process.h>
#else
#include <sys/stat.h>
#endif

#define TEST_DIR_MAX 200

/* Creates an empty directory with a unique name starting with `prefix` and writes its absolute
   path, with '/' separators, to out (TEST_DIR_MAX bytes). Exits when it cannot. */
static inline void test_tmpdir(char *out, const char *prefix)
{
#ifdef _WIN32
    static int serial = 0;
    const char *base = getenv("TEMP");
    if (!base || !*base) base = ".";
    int n = snprintf(out, TEST_DIR_MAX, "%s/%s_%d_%d", base, prefix, (int)_getpid(), serial++);
    if (n < 0 || n >= TEST_DIR_MAX) { fprintf(stderr, "temporary path too long: %s\n", base); exit(2); }
    for (char *p = out; *p; p++)
        if (*p == '\\') *p = '/';
    if (_mkdir(out) != 0) { perror("mkdir"); exit(2); }
#else
    snprintf(out, TEST_DIR_MAX, "/tmp/%s_XXXXXX", prefix);
    if (!mkdtemp(out)) { perror("mkdtemp"); exit(2); }
#endif
}

static inline int test_mkdir(const char *path)
{
#ifdef _WIN32
    return _mkdir(path);
#else
    return mkdir(path, 0700);
#endif
}

#endif
