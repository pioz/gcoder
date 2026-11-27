#ifndef GCODER_PLATFORM_H
#define GCODER_PLATFORM_H

#include <stdbool.h>
#include <stddef.h>

/* The few things that differ between POSIX systems and Windows. Paths inside gcoder always use '/';
   Windows accepts it everywhere a file is opened. */

/* Turns every '\\' into '/' on Windows; does nothing elsewhere, where '\\' is a legal name character. */
void path_normalize(char *path);
/* "/x" everywhere; on Windows also "C:/x", "C:x" and "//server/share". Expects a normalized path. */
bool path_is_absolute(const char *path);
/* The current directory, normalized. False when it cannot be read or does not fit. */
bool path_cwd(char *out, size_t size);
/* Same path, or the same existing file reached by another path (link, relative path, letter case on
   Windows). */
bool path_same_file(const char *a, const char *b);
/* Renames `from` over `to`, replacing an existing file. */
bool file_replace(const char *from, const char *to);

#endif
