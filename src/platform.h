#ifndef GCODER_PLATFORM_H
#define GCODER_PLATFORM_H

#include <stdbool.h>
#include <stddef.h>

/* The few things that differ between POSIX systems and Windows. Paths inside gcoder always use '/';
   Windows accepts it everywhere a file is opened. Every path is UTF-8, on Windows too. */

/* Call first in main. On Windows it makes the C library read file names as UTF-8 and returns the
   command line as UTF-8 (argv there is in the ANSI code page, which cannot hold every name); the
   result lives until the program ends. Elsewhere it returns argv. */
char **platform_start(int *argc, char **argv);

/* Turns every '\\' into '/' on Windows; does nothing elsewhere, where '\\' is a legal name character. */
void path_normalize(char *path);
/* "/x" everywhere; on Windows also "C:/x", "C:x" and "//server/share". Expects a normalized path. */
bool path_is_absolute(const char *path);
/* The current directory, normalized. False when it cannot be read or does not fit. */
bool path_cwd(char *out, size_t size);
/* The path made absolute and normalized, whatever form it has ("x", "./x", on Windows also "C:x",
   which is relative to the current directory of drive C). False when it does not fit. */
bool path_full(const char *path, char *out, size_t size);
/* True when the path names an existing file that is not a directory. */
bool path_is_file(const char *path);
/* Same path, or the same existing file reached by another path (link, relative path, letter case on
   Windows). */
bool path_same_file(const char *a, const char *b);
/* Renames `from` over `to`, replacing an existing file. */
bool file_replace(const char *from, const char *to);

#endif
