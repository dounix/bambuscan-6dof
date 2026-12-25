#include "common/log.h"
#include "common/win_util.h"
#include "navlib_controller.h"
#include "renderer_bridge.h"

#include <windows.h>

#include <atomic>
#include <string>

namespace {

HMODULE g_module = nullptr;
std::atomic<bool> g_dllMainReturned{false};
std::atomic<bool> g_stop{false};

std::wstring StopEventName(DWORD pid) {
  return L"Local\\BambuScan6DofStop_" + std::to_wstring(pid);
}

std::wstring SelfTestEventName(DWORD pid) {
  return L"Local\\BambuScan6DofSelfTest_" + std::to_wstring(pid);
}

std::wstring InstanceMutexName(DWORD pid) {
  return L"Local\\BambuScan6DofMutex_" + std::to_wstring(pid);
}

bambu6dof::BridgeConfig LoadConfig(const std::wstring& iniPath) {
  bambu6dof::BridgeConfig cfg;
  wchar_t buf[128]{};

  GetPrivateProfileStringW(L"bambuscan_6dof", L"log_level", L"info", buf,
                           static_cast<DWORD>(std::size(buf)), iniPath.c_str());
  cfg.logLevel = bambu6dof::WideToUtf8(buf);

  cfg.enabled = GetPrivateProfileIntW(L"bambuscan_6dof", L"enabled", 1,
                                      iniPath.c_str()) != 0;
  cfg.allowRoll = GetPrivateProfileIntW(L"bambuscan_6dof", L"allow_roll", 1,
                                        iniPath.c_str()) != 0;
  cfg.selfTestOnStart = GetPrivateProfileIntW(L"bambuscan_6dof", L"selftest", 0,
                                              iniPath.c_str()) != 0;

  GetPrivateProfileStringW(L"bambuscan_6dof", L"profile", L"Bambu Scan", buf,
                           static_cast<DWORD>(std::size(buf)), iniPath.c_str());
  if (buf[0] != L'\0') {
    cfg.profileHint = bambu6dof::WideToUtf8(buf);
  }
  return cfg;
}

void SetThreadName(const wchar_t* name) {
  using SetThreadDescriptionFn = HRESULT(WINAPI*)(HANDLE, PCWSTR);
  HMODULE k32 = GetModuleHandleW(L"kernel32.dll");
  if (!k32) {
    return;
  }
  auto fn = reinterpret_cast<SetThreadDescriptionFn>(
      reinterpret_cast<void*>(GetProcAddress(k32, "SetThreadDescription")));
  if (fn) {
    fn(GetCurrentThread(), name);
  }
}

DWORD WINAPI WorkerThread(LPVOID) {
  while (!g_dllMainReturned.load(std::memory_order_acquire)) {
    Sleep(1);
  }
  Sleep(25);
  SetThreadName(L"BambuScan6DofWorker");

  const DWORD pid = GetCurrentProcessId();
  const std::wstring moduleDir = bambu6dof::GetModuleDirectory(g_module);
  const std::wstring iniPath = moduleDir + L"\\bambuscan_6dof.ini";
  const std::wstring logPath = moduleDir + L"\\bambuscan_6dof.log";

  const bambu6dof::BridgeConfig cfg = LoadConfig(iniPath);
  bambu6dof::Logger::Get().Open(logPath, cfg.logLevel);
  LOG_INF("bambuscan_6dof starting pid=%lu dir=\"%s\"",
          static_cast<unsigned long>(pid),
          bambu6dof::WideToUtf8(moduleDir).c_str());

  HANDLE mutex = CreateMutexW(nullptr, TRUE, InstanceMutexName(pid).c_str());
  if (mutex && GetLastError() == ERROR_ALREADY_EXISTS) {
    LOG_WRN("instance mutex already exists; exiting duplicate worker");
    CloseHandle(mutex);
    bambu6dof::Logger::Get().Close();
    FreeLibraryAndExitThread(g_module, 0);
  }

  HANDLE stopEvent =
      CreateEventW(nullptr, TRUE, FALSE, StopEventName(pid).c_str());
  HANDLE selfTestEvent =
      CreateEventW(nullptr, FALSE, FALSE, SelfTestEventName(pid).c_str());

  if (!bambu6dof::RendererBridge::Get().Initialize(g_stop, 30000)) {
    LOG_ERR("RendererBridge initialization failed; unloading");
    if (stopEvent) CloseHandle(stopEvent);
    if (selfTestEvent) CloseHandle(selfTestEvent);
    if (mutex) CloseHandle(mutex);
    bambu6dof::Logger::Get().Close();
    FreeLibraryAndExitThread(g_module, 1);
  }

  bambu6dof::NavlibController navlib;
  if (!navlib.Initialize(cfg)) {
    LOG_ERR("NavlibController initialization failed; unloading");
    bambu6dof::RendererBridge::Get().Shutdown();
    if (stopEvent) CloseHandle(stopEvent);
    if (selfTestEvent) CloseHandle(selfTestEvent);
    if (mutex) CloseHandle(mutex);
    bambu6dof::Logger::Get().Close();
    FreeLibraryAndExitThread(g_module, 1);
  }

  // If attached to an already-open idle Bambu Scan window, wake the renderer
  // once so the active Viewer + CameraSnapshot are captured immediately.
  if (!bambu6dof::RendererBridge::Get().GetSnapshot().valid &&
      bambu6dof::FindMainWindowByPid(pid) != nullptr) {
    bambu6dof::RendererBridge::Get().WakeRenderers();
  }

  if (cfg.selfTestOnStart) {
    navlib.RunSimultaneous6DofSelfTest();
  }

  while (!g_stop.load(std::memory_order_acquire)) {
    if (stopEvent && WaitForSingleObject(stopEvent, 0) == WAIT_OBJECT_0) {
      LOG_INF("stop event signaled");
      break;
    }
    if (selfTestEvent &&
        WaitForSingleObject(selfTestEvent, 0) == WAIT_OBJECT_0) {
      navlib.RunSimultaneous6DofSelfTest();
    }

    const bool focused = bambu6dof::IsProcessForeground(pid);
    navlib.SetForegroundFocus(focused);

    HWND mainHwnd = bambu6dof::FindMainWindowByPid(pid);
    if (mainHwnd != nullptr) {
      bambu6dof::RendererBridge::Get().EnsureGuiTimer(mainHwnd);
      if (!bambu6dof::RendererBridge::Get().GetSnapshot().valid) {
        bambu6dof::RendererBridge::Get().WakeRenderers();
      }
    }

    Sleep(50);
  }

  navlib.Shutdown();
  bambu6dof::RendererBridge::Get().Shutdown();

  if (stopEvent) CloseHandle(stopEvent);
  if (selfTestEvent) CloseHandle(selfTestEvent);
  if (mutex) {
    ReleaseMutex(mutex);
    CloseHandle(mutex);
  }
  LOG_INF("bambuscan_6dof unloaded cleanly");
  bambu6dof::Logger::Get().Close();
  FreeLibraryAndExitThread(g_module, 0);
  return 0;
}

}  // namespace

BOOL APIENTRY DllMain(HMODULE module, DWORD reason, LPVOID) {
  if (reason == DLL_PROCESS_ATTACH) {
    g_module = module;
    DisableThreadLibraryCalls(module);
    HANDLE thread = CreateThread(nullptr, 0, WorkerThread, nullptr, 0, nullptr);
    if (thread) {
      CloseHandle(thread);
    }
    g_dllMainReturned.store(true, std::memory_order_release);
  } else if (reason == DLL_PROCESS_DETACH) {
    g_stop.store(true, std::memory_order_release);
  }
  return TRUE;
}
