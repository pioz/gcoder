#include "util.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

bool fail(Error *err, const char *fmt, ...)
{
    if (err) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(err->msg, sizeof err->msg, fmt, ap);
        va_end(ap);
    }
    return false;
}

void issue_add(IssueList *l, Severity s, const char *code, const double *xy_or_null, const char *fmt, ...)
{
    Issue it;
    memset(&it, 0, sizeof it);
    it.severity = s;
    snprintf(it.code, sizeof it.code, "%s", code);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(it.message, sizeof it.message, fmt, ap);
    va_end(ap);
    if (xy_or_null) { it.has_location = true; it.x = xy_or_null[0]; it.y = xy_or_null[1]; }
    LIST_PUSH(l, it);
}

bool issues_have_error(const IssueList *l)
{
    for (int i = 0; i < l->count; i++)
        if (l->items[i].severity == SEV_ERROR) return true;
    return false;
}

void issues_free(IssueList *l)
{
    free(l->items);
    l->items = NULL;
    l->count = l->cap = 0;
}

void sb_printf(StrBuf *sb, const char *fmt, ...)
{
    va_list ap, ap2;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    int n = vsnprintf(NULL, 0, fmt, ap);
    va_end(ap);
    if (n < 0) { va_end(ap2); return; }
    if (sb->len + (size_t)n + 1 > sb->cap) {
        size_t cap = sb->cap ? sb->cap : 256;
        while (cap < sb->len + (size_t)n + 1) cap *= 2;
        sb->data = realloc(sb->data, cap);
        if (!sb->data) abort();
        sb->cap = cap;
    }
    vsnprintf(sb->data + sb->len, sb->cap - sb->len, fmt, ap2);
    va_end(ap2);
    sb->len += (size_t)n;
}

void sb_free(StrBuf *sb)
{
    free(sb->data);
    sb->data = NULL;
    sb->len = sb->cap = 0;
}

double print_mm(double v)
{
    return v < 0 && v > -0.0005 ? 0.0 : v;
}

bool glob_match(const char *pattern, const char *s)
{
    const char *star = NULL, *resume = NULL;   /* the last '*' and where its run currently ends */
    while (*s) {
        if (*pattern == '*') { star = pattern++; resume = s; }
        else if (*pattern == '?' || *pattern == *s) { pattern++; s++; }
        else if (star) { pattern = star + 1; s = ++resume; }
        else return false;
    }
    while (*pattern == '*') pattern++;
    return *pattern == '\0';
}

int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

int arc_chord_count(double radius, double sweep, double sagitta)
{
    double step = 2 * PI;
    if (radius > 0) {
        double c = 1.0 - sagitta / radius;
        step = c <= -1 ? 2 * PI : 2 * acos(c);
    }
    int n = (int)ceil(fabs(sweep) / step);
    return n < 1 ? 1 : n;
}
