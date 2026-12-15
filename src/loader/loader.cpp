#include "common/win_util.h"

#include <windows.h>
#include <tlhelp32.h>

#include <cstdint>
#include <cstdio>
#include <cwctype>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr wchar_t kDefaultExe[] =
    L"C:\\Program Files\\Bambu Scan\\Bambu Scan\\Bambu Scan.exe";
constexpr wchar_t kDefaultProcess[] = L"Bambu Scan.exe";
constexpr wchar_t kDefaultDllName[] = L"bambuscan_6dof.dll";

std::wstring ToLower(const std::wstring& s) {
  std::wstring out = s;
  for (wchar_t& c : out) {
    c = static_cast<wchar_t>(std::towlower(c));
  }
  return out;
}

bool IsDigits(const std::wstring& s) {
  if (s.empty()) return false;
  for (wchar_t c : s) {
    if (!std::iswdigit(c)) return false;
  }
  return true;
}

bool IsPe64(const std::wstring& path, bool* is64Out) {
  std::ifstream f(std::filesystem::path(path), std::ios::binary);
  if (!f) return false;
  IMAGE_DOS_HEADER dos{};
  f.read(reinterpret_cast<char*>(&dos), sizeof(dos));
  if (!f || dos.e_magic != IMAGE_DOS_SIGNATURE) return false;
  f.seekg(dos.e_lfanew, std::ios::beg);
  DWORD sig = 0;
  IMAGE_FILE_HEADER hdr{};
  f.read(reinterpret_cast<char*>(&sig), sizeof(sig));
  f.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
  if (!f || sig != IMAGE_NT_SIGNATURE) return false;
  *is64Out = (hdr.Machine == IMAGE_FILE_MACHINE_AMD64);
  return true;
}

bool IsProcess64Bit(HANDLE proc) {
  using IsWow64Process2Fn = BOOL(WINAPI*)(HANDLE, USHORT*, USHORT*);
  HMODULE k32 = GetModuleHandleW(L"kernel32.dll");
  auto fn2 = k32 ? reinterpret_cast<IsWow64Process2Fn>(
                       reinterpret_cast<void*>(
                           GetProcAddress(k32, "IsWow64Process2")))
                 : nullptr;
  if (fn2) {
    USHORT procMachine = 0;
    USHORT nativeMachine = 0;
    if (fn2(proc, &procMachine, &nativeMachine)) {
      if (procMachine == IMAGE_FILE_MACHINE_UNKNOWN) {
        return nativeMachine == IMAGE_FILE_MACHINE_AMD64;
      }
      return procMachine == IMAGE_FILE_MACHINE_AMD64;
    }
  }
  BOOL wow64 = FALSE;
  if (IsWow64Process(proc, &wow64)) {
    return wow64 == FALSE;
  }
  return true;
}

std::vector<DWORD> FindPidsByName(const std::wstring& name) {
  std::vector<DWORD> pids;
  const std::wstring targetLow = ToLower(name);
  HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
  if (snap == INVALID_HANDLE_VALUE) {
    return pids;
  }
  PROCESSENTRY32W pe{};
  pe.dwSize = sizeof(pe);
  if (Process32FirstW(snap, &pe)) {
    do {
      if (ToLower(pe.szExeFile) == targetLow) {
        pids.push_back(pe.th32ProcessID);
      }
    } while (Process32NextW(snap, &pe));
  }
  CloseHandle(snap);
  return pids;
}

bool IsModuleLoaded(DWORD pid, const std::wstring& dllPath) {
  const std::wstring targetFull = ToLower(dllPath);
  const std::wstring targetBase =
      ToLower(std::filesystem::path(dllPath).filename().wstring());
  HANDLE snap =
      CreateToolhelp32Snapshot(TH32CS_SNAPMODULE | TH32CS_SNAPMODULE32, pid);
  if (snap == INVALID_HANDLE_VALUE) {
    return false;
  }
  MODULEENTRY32W me{};
  me.dwSize = sizeof(me);
  bool found = false;
  if (Module32FirstW(snap, &me)) {
    do {
      if (ToLower(me.szExePath) == targetFull ||
          ToLower(me.szModule) == targetBase) {
        found = true;
        break;
      }
    } while (Module32NextW(snap, &me));
  }
  CloseHandle(snap);
  return found;
}

bool InjectDll(HANDLE proc, DWORD pid, const std::wstring& dllPath) {
  if (IsModuleLoaded(pid, dllPath)) {
    std::wprintf(L"DLL already loaded in pid %lu: %ls\n", pid, dllPath.c_str());
    return true;
  }

  const size_t bytes = (dllPath.size() + 1) * sizeof(wchar_t);
  void* remoteMem = VirtualAllocEx(proc, nullptr, bytes,
                                   MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
  if (!remoteMem) {
    std::fprintf(stderr, "VirtualAllocEx failed: %s\n",
                 bambu6dof::GetLastErrorString().c_str());
    return false;
  }

  SIZE_T written = 0;
  if (!WriteProcessMemory(proc, remoteMem, dllPath.c_str(), bytes, &written) ||
      written != bytes) {
    std::fprintf(stderr, "WriteProcessMemory failed: %s\n",
                 bambu6dof::GetLastErrorString().c_str());
    VirtualFreeEx(proc, remoteMem, 0, MEM_RELEASE);
    return false;
  }

  HMODULE k32 = GetModuleHandleW(L"kernel32.dll");
  auto loadLib = reinterpret_cast<LPTHREAD_START_ROUTINE>(
      reinterpret_cast<void*>(GetProcAddress(k32, "LoadLibraryW")));
  if (!loadLib) {
    VirtualFreeEx(proc, remoteMem, 0, MEM_RELEASE);
    std::fprintf(stderr, "GetProcAddress(LoadLibraryW) failed\n");
    return false;
  }

  HANDLE remoteThread = CreateRemoteThread(proc, nullptr, 0, loadLib,
                                           remoteMem, 0, nullptr);
  if (!remoteThread) {
    std::fprintf(stderr, "CreateRemoteThread failed: %s\n",
                 bambu6dof::GetLastErrorString().c_str());
    VirtualFreeEx(proc, remoteMem, 0, MEM_RELEASE);
    return false;
  }

  const DWORD wait = WaitForSingleObject(remoteThread, 15000);
  CloseHandle(remoteThread);
  VirtualFreeEx(proc, remoteMem, 0, MEM_RELEASE);

  if (wait != WAIT_OBJECT_0) {
    std::fprintf(stderr, "Remote LoadLibraryW timed out or failed (wait=%lu)\n",
                 wait);
    return false;
  }

  if (!IsModuleLoaded(pid, dllPath)) {
    std::fprintf(stderr,
                 "LoadLibraryW returned NULL in pid %lu (check dependencies "
                 "or elevation)\n",
                 pid);
    return false;
  }
  return true;
}

DWORD ResolveTargetPid(const std::wstring& target) {
  if (IsDigits(target)) {
    return static_cast<DWORD>(std::wcstoul(target.c_str(), nullptr, 10));
  }
  const auto pids = FindPidsByName(target);
  if (pids.empty()) {
    return 0;
  }
  return pids.front();
}

void PrintUsage() {
  std::wprintf(
      L"Usage:\n"
      L"  bambuscan_6dof.exe [--exe <path>] [--dll <path>]  (attach if running, else launch)\n"
      L"  bambuscan_6dof.exe --launch [--exe <path>] [--dll <path>]\n"
      L"  bambuscan_6dof.exe --attach [pid|name] [--dll <path>]\n"
      L"  bambuscan_6dof.exe --unload [pid|name] [--dll <path>]\n"
      L"  bambuscan_6dof.exe --selftest [pid|name]\n"
      L"  bambuscan_6dof.exe --status [pid|name] [--dll <path>]\n");
}

std::wstring TrimAndUnquote(const std::wstring& s) {
  size_t a = 0;
  while (a < s.size() && std::iswspace(s[a])) ++a;
  size_t b = s.size();
  while (b > a && std::iswspace(s[b - 1])) --b;
  if (b - a >= 2 && s[a] == L'"' && s[b - 1] == L'"') {
    ++a;
    --b;
  }
  return s.substr(a, b - a);
}

std::wstring ResolveConfiguredExePath(const std::wstring& selfDir) {
  std::wstring exe = kDefaultExe;

  const std::wstring iniPath = selfDir + L"\\bambuscan_6dof.ini";
  if (std::filesystem::exists(iniPath)) {
    std::wstring buf(4096, L'\0');
    const DWORD n = GetPrivateProfileStringW(
        L"bambuscan_6dof", L"exe_path", L"", buf.data(),
        static_cast<DWORD>(buf.size()), iniPath.c_str());
    if (n > 0) {
      buf.resize(n);
      const std::wstring trimmed = TrimAndUnquote(buf);
      if (!trimmed.empty()) {
        exe = trimmed;
      }
    }
  }

  std::wstring envBuf(4096, L'\0');
  const DWORD envLen = GetEnvironmentVariableW(
      L"BAMBUSCAN_EXE", envBuf.data(), static_cast<DWORD>(envBuf.size()));
  if (envLen > 0 && envLen < envBuf.size()) {
    envBuf.resize(envLen);
    const std::wstring trimmed = TrimAndUnquote(envBuf);
    if (!trimmed.empty()) {
      exe = trimmed;
    }
  }
  return exe;
}

}  // namespace

int wmain(int argc, wchar_t** argv) {
  const std::wstring selfDir = bambu6dof::GetModuleDirectory(nullptr);
  std::wstring mode = L"--auto";
  std::wstring target = kDefaultProcess;
  bool targetSpecified = false;
  std::wstring exePath = ResolveConfiguredExePath(selfDir);
  std::wstring dllPath = selfDir + L"\\" + kDefaultDllName;

  for (int i = 1; i < argc; ++i) {
    const std::wstring arg = argv[i];
    if (arg == L"--help" || arg == L"-h") {
      PrintUsage();
      return 0;
    } else if (arg == L"--auto" || arg == L"--launch" || arg == L"--attach" ||
               arg == L"--unload" || arg == L"--selftest" ||
               arg == L"--status") {
      mode = arg;
      if (i + 1 < argc && argv[i + 1][0] != L'-') {
        target = argv[++i];
        targetSpecified = true;
      }
    } else if (arg == L"--exe" && i + 1 < argc) {
      exePath = TrimAndUnquote(argv[++i]);
    } else if (arg == L"--dll" && i + 1 < argc) {
      dllPath = argv[++i];
    } else {
      std::fwprintf(stderr, L"Unknown argument: %ls\n", arg.c_str());
      PrintUsage();
      return 2;
    }
  }

  if (!targetSpecified && !exePath.empty()) {
    const std::wstring exeName =
        std::filesystem::path(exePath).filename().wstring();
    if (!exeName.empty()) {
      target = exeName;
    }
  }

  std::error_code ec;
  dllPath = std::filesystem::weakly_canonical(dllPath, ec).wstring();

  if (mode == L"--auto") {
    const DWORD existingPid = ResolveTargetPid(target);
    if (existingPid != 0) {
      mode = L"--attach";
    } else {
      mode = L"--launch";
    }
  }

  if (mode == L"--launch") {
    if (!std::filesystem::exists(exePath)) {
      std::fwprintf(stderr, L"Executable not found: %ls\n", exePath.c_str());
      return 1;
    }
    if (!std::filesystem::exists(dllPath)) {
      std::fwprintf(stderr, L"DLL not found: %ls\n", dllPath.c_str());
      return 1;
    }
    bool dll64 = false;
    if (!IsPe64(dllPath, &dll64) || !dll64) {
      std::fwprintf(stderr, L"DLL must be x64 PE: %ls\n", dllPath.c_str());
      return 1;
    }

    const std::wstring workDir =
        std::filesystem::path(exePath).parent_path().wstring();
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    if (!CreateProcessW(exePath.c_str(), nullptr, nullptr, nullptr, FALSE,
                        CREATE_SUSPENDED, nullptr, workDir.c_str(), &si, &pi)) {
      std::fprintf(stderr, "CreateProcessW failed: %s\n",
                   bambu6dof::GetLastErrorString().c_str());
      return 1;
    }

    if (!IsProcess64Bit(pi.hProcess)) {
      std::fprintf(stderr, "Target process is not x64\n");
      TerminateProcess(pi.hProcess, 1);
      CloseHandle(pi.hThread);
      CloseHandle(pi.hProcess);
      return 1;
    }

    const bool ok = InjectDll(pi.hProcess, pi.dwProcessId, dllPath);
    ResumeThread(pi.hThread);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    if (!ok) {
      return 1;
    }
    std::wprintf(L"Launched pid %lu and injected %ls\n", pi.dwProcessId,
                 dllPath.c_str());
    return 0;
  }

  const DWORD pid = ResolveTargetPid(target);
  if (pid == 0) {
    std::fwprintf(stderr, L"Target process not found: %ls\n", target.c_str());
    return 1;
  }

  if (mode == L"--status") {
    const bool loaded = IsModuleLoaded(pid, dllPath);
    std::wprintf(L"pid=%lu loaded=%ls dll=%ls\n", pid,
                 loaded ? L"true" : L"false", dllPath.c_str());
    return loaded ? 0 : 3;
  }

  if (mode == L"--selftest") {
    const std::wstring evName =
        L"Local\\BambuScan6DofSelfTest_" + std::to_wstring(pid);
    HANDLE ev = OpenEventW(EVENT_MODIFY_STATE, FALSE, evName.c_str());
    if (!ev) {
      std::fprintf(stderr,
                   "Could not open self-test event for pid %lu: %s\n", pid,
                   bambu6dof::GetLastErrorString().c_str());
      return 1;
    }
    SetEvent(ev);
    CloseHandle(ev);
    std::wprintf(L"Self-test signaled for pid %lu (check bambuscan_6dof.log)\n",
                 pid);
    return 0;
  }

  if (mode == L"--unload") {
    const std::wstring evName =
        L"Local\\BambuScan6DofStop_" + std::to_wstring(pid);
    HANDLE ev = OpenEventW(EVENT_MODIFY_STATE, FALSE, evName.c_str());
    if (!ev) {
      if (!IsModuleLoaded(pid, dllPath)) {
        std::wprintf(L"DLL is not loaded in pid %lu\n", pid);
        return 0;
      }
      std::fprintf(stderr, "Could not open stop event for pid %lu: %s\n", pid,
                   bambu6dof::GetLastErrorString().c_str());
      return 1;
    }
    SetEvent(ev);
    CloseHandle(ev);

    for (int i = 0; i < 60; ++i) {
      if (!IsModuleLoaded(pid, dllPath)) {
        std::wprintf(L"Unloaded cleanly from pid %lu\n", pid);
        return 0;
      }
      Sleep(100);
    }
    std::fprintf(stderr, "Timed out waiting for DLL unload from pid %lu\n",
                 pid);
    return 1;
  }

  // --attach
  if (!std::filesystem::exists(dllPath)) {
    std::fwprintf(stderr, L"DLL not found: %ls\n", dllPath.c_str());
    return 1;
  }
  bool dll64 = false;
  if (!IsPe64(dllPath, &dll64) || !dll64) {
    std::fwprintf(stderr, L"DLL must be x64 PE: %ls\n", dllPath.c_str());
    return 1;
  }

  HANDLE proc = OpenProcess(PROCESS_CREATE_THREAD | PROCESS_QUERY_INFORMATION |
                                PROCESS_VM_OPERATION | PROCESS_VM_WRITE |
                                PROCESS_VM_READ,
                            FALSE, pid);
  if (!proc) {
    std::fprintf(stderr, "OpenProcess(%lu) failed: %s\n", pid,
                 bambu6dof::GetLastErrorString().c_str());
    return 1;
  }
  if (!IsProcess64Bit(proc)) {
    std::fprintf(stderr, "Target pid %lu is not x64\n", pid);
    CloseHandle(proc);
    return 1;
  }

  const bool ok = InjectDll(proc, pid, dllPath);
  CloseHandle(proc);
  if (!ok) {
    return 1;
  }
  std::wprintf(L"Attached %ls to pid %lu\n", dllPath.c_str(), pid);
  return 0;
}
