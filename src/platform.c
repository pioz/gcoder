#include "platform.h"

#include <stdio.h>
#include <string.h>

#ifdef _WIN32

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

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
    DWORD n = GetCurrentDirectoryA((DWORD)size, out);
    if (n == 0 || n >= size) return false;
    path_normalize(out);
    return true;
}

static bool file_identity(const char *path, BY_HANDLE_FILE_INFORMATION *info)
{
    HANDLE h = CreateFileA(path, 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, NULL, OPEN_EXISTING,
                           FILE_FLAG_BACKUP_SEMANTICS, NULL);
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
    return MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING) != 0;
}

#else

#include <sys/stat.h>
#include <unistd.h>

void path_normalize(char *path) { (void)path; }

bool path_is_absolute(const char *path) { return path[0] == '/'; }

bool path_cwd(char *out, size_t size) { return getcwd(out, size) != NULL; }

bool path_same_file(const char *a, const char *b)
{
    if (strcmp(a, b) == 0) return true;
    struct stat sa, sb;
    return stat(a, &sa) == 0 && stat(b, &sb) == 0 && sa.st_dev == sb.st_dev && sa.st_ino == sb.st_ino;
}

bool file_replace(const char *from, const char *to) { return rename(from, to) == 0; }

#endif
