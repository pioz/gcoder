#ifndef GCODER_UTIL_H
#define GCODER_UTIL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>

typedef struct { char msg[512]; } Error;
/* Formats into err (when not NULL) and returns false. */
bool fail(Error *err, const char *fmt, ...);

typedef enum { SEV_WARNING, SEV_ERROR } Severity;
typedef struct {
    Severity severity;
    char code[24];
    char message[256];
    bool has_location; double x, y;   /* machine XY */
} Issue;
typedef struct { Issue *items; int count, cap; } IssueList;
void issue_add(IssueList *l, Severity s, const char *code, const double *xy_or_null, const char *fmt, ...);
bool issues_have_error(const IssueList *l);
void issues_free(IssueList *l);

/* v, or 0 when it would print as "-0.000" with three decimals. */
double print_mm(double v);
/* Whole-string match of s against a pattern where '*' is any run of characters (also none) and
   '?' is any one character; everything else is literal and case matters. */
bool glob_match(const char *pattern, const char *s);

typedef struct { char *data; size_t len, cap; } StrBuf;
void sb_printf(StrBuf *sb, const char *fmt, ...);
void sb_free(StrBuf *sb);

#define ISSUE_IGNORED_DIFFERENCE "ignored_difference"   /* the code of the warning toolpath_report_ignored adds */

#ifndef PI                        /* raylib defines its own, in the one file that includes it */
#define PI 3.14159265358979323846
#endif

typedef struct { double *items; int count, cap; } DoubleList;
int cmp_double(const void *a, const void *b);     /* for qsort: ascending */

/* Appends v to a { T *items; int count, cap; } list; aborts on out of memory. */
#define LIST_PUSH(list, v) \
    do { \
        if ((list)->count == (list)->cap) { \
            (list)->cap = (list)->cap ? (list)->cap * 2 : 8; \
            (list)->items = realloc((list)->items, (size_t)(list)->cap * sizeof *(list)->items); \
            if (!(list)->items) abort(); \
        } \
        (list)->items[(list)->count++] = (v); \
    } while (0)

/* How many equal chords replace an arc of the given radius and sweep (radians, either sign) so that
   none is farther than `sagitta` from it. At least 1. */
int arc_chord_count(double radius, double sweep, double sagitta);

#endif
