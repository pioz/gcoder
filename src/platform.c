#include "platform.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#include <locale.h>

/* UTF-8 to UTF-16, malloc'd; NULL when the text is not valid UTF-8. */
static wchar_t *widen(const char *s)
{
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s, -1, NULL, 0);
    if (n <= 0) return NULL;
    wchar_t *w = malloc((size_t)n * sizeof *w);
    if (!w) abort();
    MultiByteToWideChar(CP_UTF8, 0, s, -1, w, n);
    return w;
}

/* UTF-16 to UTF-8, malloc'd. */
static char *narrow(const wchar_t *w)
{
    int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, NULL, 0, NULL, NULL);
    if (n <= 0) return NULL;
    char *s = malloc((size_t)n);
    if (!s) abort();
    WideCharToMultiByte(CP_UTF8, 0, w, -1, s, n, NULL, NULL);
    return s;
}

char **platform_start(int *argc, char **argv)
{
    /* the universal C runtime then takes the names given to fopen and remove as UTF-8 */
    setlocale(LC_CTYPE, ".UTF-8");
    int n = 0;
    wchar_t **wide = CommandLineToArgvW(GetCommandLineW(), &n);
    if (!wide || n < 1) return argv;
    char **out = calloc((size_t)n + 1, sizeof *out);
    if (!out) abort();
    for (int i = 0; i < n; i++) {
        out[i] = narrow(wide[i]);
        if (!out[i]) { LocalFree(wide); return argv; }
    }
    LocalFree(wide);
    *argc = n;
    return out;
}

void path_normalize(char *path)
{
    for (; *path; path++)
        if (*path == '\\') *path = '/';
}

bool path_is_absolute(const char *path)
{
    if (path[0] == '/') return true;
    bool letter = (path[0] >= 'A' && path[0] <= 'Z') || (path[0] >= 'a' && path[0] <= 'z');
    return letter && path[1] == ':';
}

bool path_cwd(char *out, size_t size)
{
    wchar_t wide[1024];
    DWORD n = GetCurrentDirectoryW(sizeof wide / sizeof *wide, wide);
    if (n == 0 || n >= sizeof wide / sizeof *wide) return false;
    char *s = narrow(wide);
    bool fits = s && strlen(s) < size;
    if (fits) {
        memcpy(out, s, strlen(s) + 1);
        path_normalize(out);
    }
    free(s);
    return fits;
}

bool path_full(const char *path, char *out, size_t size)
{
    wchar_t *wide = widen(path), full[1024];
    if (!wide) return false;
    DWORD n = GetFullPathNameW(wide, sizeof full / sizeof *full, full, NULL);
    free(wide);
    if (n == 0 || n >= sizeof full / sizeof *full) return false;
    char *s = narrow(full);
    bool fits = s && strlen(s) < size;
    if (fits) {
        memcpy(out, s, strlen(s) + 1);
        path_normalize(out);
    }
    free(s);
    return fits;
}

bool path_is_file(const char *path)
{
    wchar_t *wide = widen(path);
    if (!wide) return false;
    DWORD attrs = GetFileAttributesW(wide);
    free(wide);
    return attrs != INVALID_FILE_ATTRIBUTES && !(attrs & FILE_ATTRIBUTE_DIRECTORY);
}

static bool file_identity(const char *path, BY_HANDLE_FILE_INFORMATION *info)
{
    wchar_t *wide = widen(path);
    if (!wide) return false;
    HANDLE h = CreateFileW(wide, 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, NULL, OPEN_EXISTING,
                           FILE_FLAG_BACKUP_SEMANTICS, NULL);
    free(wide);
    if (h == INVALID_HANDLE_VALUE) return false;
    bool ok = GetFileInformationByHandle(h, info) != 0;
    CloseHandle(h);
    return ok;
}

bool path_same_file(const char *a, const char *b)
{
    if (strcmp(a, b) == 0) return true;
    BY_HANDLE_FILE_INFORMATION ia, ib;
    return file_identity(a, &ia) && file_identity(b, &ib)
        && ia.dwVolumeSerialNumber == ib.dwVolumeSerialNumber
        && ia.nFileIndexHigh == ib.nFileIndexHigh && ia.nFileIndexLow == ib.nFileIndexLow;
}

bool file_replace(const char *from, const char *to)
{
    wchar_t *wf = widen(from), *wt = widen(to);
    bool ok = wf && wt && MoveFileExW(wf, wt, MOVEFILE_REPLACE_EXISTING) != 0;
    free(wf);
    free(wt);
    return ok;
}

#else

#include <sys/stat.h>
#include <unistd.h>

char **platform_start(int *argc, char **argv) { (void)argc; return argv; }

void path_normalize(char *path) { (void)path; }

bool path_is_absolute(const char *path) { return path[0] == '/'; }

bool path_cwd(char *out, size_t size) { return getcwd(out, size) != NULL; }

bool path_full(const char *path, char *out, size_t size)
{
    if (path[0] == '/') return (size_t)snprintf(out, size, "%s", path) < size;
    char cwd[1024];
    return getcwd(cwd, sizeof cwd) != NULL && (size_t)snprintf(out, size, "%s/%s", cwd, path) < size;
}

bool path_is_file(const char *path)
{
    struct stat st;
    return stat(path, &st) == 0 && S_ISREG(st.st_mode);
}

bool path_same_file(const char *a, const char *b)
{
    if (strcmp(a, b) == 0) return true;
    struct stat sa, sb;
    return stat(a, &sa) == 0 && stat(b, &sb) == 0 && sa.st_dev == sb.st_dev && sa.st_ino == sb.st_ino;
}

bool file_replace(const char *from, const char *to) { return rename(from, to) == 0; }

#endif
