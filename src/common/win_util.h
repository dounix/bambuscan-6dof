#pragma once

#include <windows.h>

#include <cstddef>
#include <string>

namespace bambu6dof {

std::wstring GetModuleDirectory(HMODULE module);
std::string GetLastErrorString(DWORD err = GetLastError());
std::string WideToUtf8(const std::wstring& s);
std::wstring Utf8ToWide(const std::string& s);

bool IsReadable(const void* ptr, size_t size);
HWND FindMainWindowByPid(DWORD pid);
bool IsProcessForeground(DWORD pid);

}  // namespace bambu6dof
