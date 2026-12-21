/*
 * hwmoncpu.exe - reads the Intel CPU package temperature and power through the PawnIO driver and publishes the two
 * numbers in shared memory, so the tray app can show them without administrator rights.
 *
 * Runs as a scheduled task under SYSTEM (PawnIO only opens for administrators), installed in Program Files.
 * Needs PawnIO and, next to this exe, the signed IntelMSR.bin module from PawnIO.Modules.
 */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <sddl.h>
#include <stdio.h>
#include <stdlib.h>

typedef HRESULT (WINAPI *open_fn)(HANDLE *);
typedef HRESULT (WINAPI *load_fn)(HANDLE, const UCHAR *, SIZE_T);
typedef HRESULT (WINAPI *exec_fn)(HANDLE, const char *, const ULONG64 *, SIZE_T, ULONG64 *, SIZE_T, SIZE_T *);

typedef struct { DWORD magic; DWORD version; float temp; float power; ULONGLONG tick; } shared_t;
#define MAGIC 0x544D5748        /* "HWMT" */

static HANDLE g_pawn;
static exec_fn g_exec;

static int msr(ULONG64 reg, ULONG64 *value)
{
    SIZE_T n = 0;
    return SUCCEEDED(g_exec(g_pawn, "ioctl_read_msr", &reg, 1, value, 1, &n)) && n == 1;
}

static int fail(int code, const char *what)
{
    printf("hwmoncpu: %s (error %lu)\n", what, GetLastError());
    return code;
}

int wmain(void)
{
    wchar_t dir[MAX_PATH], path[MAX_PATH];

    if (!GetEnvironmentVariableW(L"ProgramFiles", dir, MAX_PATH)) return fail(2, "no Program Files folder");
    swprintf(path, MAX_PATH, L"%ls\\PawnIO\\PawnIOLib.dll", dir);
    HMODULE lib = LoadLibraryExW(path, NULL, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
    if (!lib) return fail(2, "PawnIO is not installed");
    open_fn p_open = (open_fn)GetProcAddress(lib, "pawnio_open");
    load_fn p_load = (load_fn)GetProcAddress(lib, "pawnio_load");
    g_exec = (exec_fn)GetProcAddress(lib, "pawnio_execute");
    if (!p_open || !p_load || !g_exec) return fail(2, "unexpected PawnIOLib.dll");

    GetModuleFileNameW(NULL, dir, MAX_PATH);
    wchar_t *slash = wcsrchr(dir, L'\\');
    if (slash) *slash = 0;
    swprintf(path, MAX_PATH, L"%ls\\IntelMSR.bin", dir);
    FILE *f = _wfopen(path, L"rb");
    if (!f) return fail(4, "IntelMSR.bin is missing");
    static UCHAR blob[256 * 1024];
    size_t len = fread(blob, 1, sizeof blob, f);
    fclose(f);

    if (FAILED(p_open(&g_pawn))) return fail(3, "cannot open PawnIO (needs administrator rights)");
    if (FAILED(p_load(g_pawn, blob, len))) return fail(4, "PawnIO did not accept IntelMSR.bin");

    ULONG64 v, unit;
    if (!msr(0x1A2, &v)) return fail(5, "cannot read the CPU");
    int tjmax = (int)(v >> 16) & 0xFF;
    if (!msr(0x606, &unit)) return fail(5, "cannot read the CPU");
    double joules = 1.0 / (double)(1u << ((unit >> 8) & 0x1F));

    /* everyone may read the two numbers, only SYSTEM may write them */
    SECURITY_ATTRIBUTES sa = { sizeof sa, NULL, FALSE };
    if (!ConvertStringSecurityDescriptorToSecurityDescriptorW(L"D:(A;;GA;;;SY)(A;;GR;;;AU)", SDDL_REVISION_1,
                                                             &sa.lpSecurityDescriptor, NULL))
        return fail(6, "security descriptor");
    HANDLE map = CreateFileMappingW(INVALID_HANDLE_VALUE, &sa, PAGE_READWRITE, 0, sizeof(shared_t), L"Global\\HwmonCpu");
    if (!map || GetLastError() == ERROR_ALREADY_EXISTS) return fail(6, "shared memory (already running?)");
    volatile shared_t *out = MapViewOfFile(map, FILE_MAP_WRITE, 0, 0, sizeof(shared_t));
    if (!out) return fail(6, "shared memory");

    /* must keep its turn when every core is busy: that is when the temperature matters. It sleeps nearly always. */
    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);

    DWORD last_energy = 0;
    ULONGLONG last_tick = 0;
    for (;;) {
        float temp = -1, power = -1;
        ULONGLONG now = GetTickCount64();
        if (msr(0x1B1, &v)) temp = (float)(tjmax - ((int)(v >> 16) & 0x7F));
        if (msr(0x611, &v)) {
            DWORD energy = (DWORD)v;                            /* 32 bit counter, wraps */
            if (last_tick && now > last_tick && now - last_tick < 5000)
                power = (float)((double)(DWORD)(energy - last_energy) * joules * 1000.0 / (double)(now - last_tick));
            last_energy = energy;
            last_tick = now;
        }
        out->temp = temp;
        out->power = power;
        out->tick = now;
        out->version = 1;
        out->magic = MAGIC;
        Sleep(1000);
    }
}
