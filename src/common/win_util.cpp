#include "common/win_util.h"

#include <cstdint>
#include <vector>

namespace bambu6dof {

std::wstring GetModuleDirectory(HMODULE module) {
  std::vector<wchar_t> buf(MAX_PATH, L'\0');
  for (;;) {
    const DWORD n = GetModuleFileNameW(module, buf.data(),
                                       static_cast<DWORD>(buf.size()));
    if (n == 0) {
      return L".";
    }
    if (n < buf.size() - 1) {
      std::wstring path(buf.data(), n);
      const size_t slash = path.find_last_of(L"\\/");
      return slash == std::wstring::npos ? L"." : path.substr(0, slash);
    }
    buf.resize(buf.size() * 2, L'\0');
  }
}

std::string GetLastErrorString(DWORD err) {
  LPSTR msg = nullptr;
  const DWORD len = FormatMessageA(
      FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM |
          FORMAT_MESSAGE_IGNORE_INSERTS,
      nullptr, err, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
      reinterpret_cast<LPSTR>(&msg), 0, nullptr);
  std::string out;
  if (len > 0 && msg) {
    out.assign(msg, len);
    while (!out.empty() && (out.back() == '\r' || out.back() == '\n')) {
      out.pop_back();
    }
    LocalFree(msg);
  } else {
    out = "error " + std::to_string(err);
  }
  return out;
}

std::string WideToUtf8(const std::wstring& s) {
  if (s.empty()) {
    return {};
  }
  const int n = WideCharToMultiByte(
      CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0, nullptr, nullptr);
  if (n <= 0) {
    return {};
  }
  std::string out(static_cast<size_t>(n), '\0');
  WideCharToMultiByte(CP_UTF8, 0, s.data(), static_cast<int>(s.size()),
                      out.data(), n, nullptr, nullptr);
  return out;
}

std::wstring Utf8ToWide(const std::string& s) {
  if (s.empty()) {
    return {};
  }
  const int n = MultiByteToWideChar(
      CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
  if (n <= 0) {
    return {};
  }
  std::wstring out(static_cast<size_t>(n), L'\0');
  MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()),
                      out.data(), n);
  return out;
}

bool IsReadable(const void* ptr, size_t size) {
  if (!ptr || size == 0) {
    return false;
  }
  MEMORY_BASIC_INFORMATION info{};
  if (VirtualQuery(ptr, &info, sizeof(info)) == 0) {
    return false;
  }
  if (info.State != MEM_COMMIT ||
      (info.Protect & (PAGE_NOACCESS | PAGE_GUARD)) != 0) {
    return false;
  }
  const auto start = reinterpret_cast<const uint8_t*>(ptr);
  const auto end = start + size;
  const auto regionEnd =
      reinterpret_cast<const uint8_t*>(info.BaseAddress) + info.RegionSize;
  return end <= regionEnd;
}

HWND FindMainWindowByPid(DWORD pid) {
  struct Ctx {
    DWORD pid;
    HWND best;
    long bestArea;
  } ctx{pid, nullptr, 0};

  EnumWindows(
      [](HWND hwnd, LPARAM lp) -> BOOL {
        auto* c = reinterpret_cast<Ctx*>(lp);
        DWORD wpid = 0;
        GetWindowThreadProcessId(hwnd, &wpid);
        if (wpid != c->pid || !IsWindowVisible(hwnd)) {
          return TRUE;
        }
        RECT r{};
        if (GetWindowRect(hwnd, &r)) {
          const long area = (r.right - r.left) * (r.bottom - r.top);
          if (area > c->bestArea) {
            c->bestArea = area;
            c->best = hwnd;
          }
        }
        return TRUE;
      },
      reinterpret_cast<LPARAM>(&ctx));
  return ctx.best;
}

bool IsProcessForeground(DWORD pid) {
  HWND fg = GetForegroundWindow();
  if (!fg) {
    return false;
  }
  DWORD fgPid = 0;
  GetWindowThreadProcessId(fg, &fgPid);
  return fgPid == pid;
}

}  // namespace bambu6dof
