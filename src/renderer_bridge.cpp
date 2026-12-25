#include "renderer_bridge.h"

#include "common/log.h"
#include "common/win_util.h"
#include "offset_probe.h"

#include <windows.h>

#include <cmath>
#include <cstring>

namespace bambu6dof {

namespace {

using ViewerFrameFn = void(__fastcall*)(void* viewer);
using ViewerGetViewPortFn = void*(__fastcall*)(void* viewer, int32_t out[4]);
using ViewerGetFrameCountFn = int(__fastcall*)(void* viewer);
using ModelGetBBoxFn = void*(__fastcall*)(void* model, float out[16]);
using QtRefreshFn = void(__fastcall*)(void* viewer);
using OrthoGetTranslateFn = void*(__fastcall*)(void* cam, double out[3]);
using OrthoGetRotateFn = void*(__fastcall*)(void* cam, double out[4]);
using OrthoSetTranslateFn = void(__fastcall*)(void* cam, const double vec[3]);
using OrthoSetRotateFn = void(__fastcall*)(void* cam, const double quat[4]);
using OrthoBestViewFn = void(__fastcall*)(void* cam, float margin);
using PerspGetDoubleFn = double(__fastcall*)(const void* cam);
using PerspGetTranslateFn = void*(__fastcall*)(const void* cam, double out[3]);
using PerspGetRotateFn = void*(__fastcall*)(const void* cam, double out[4]);
using PerspSetMatrixFn = void(__fastcall*)(void* cam, const double mat[16]);
using PerspSetFovYFn = void(__fastcall*)(void* cam, double fovDeg);
using PerspResetViewFn = void(__fastcall*)(void* cam);

void* ResolveProc(HMODULE mod, const char* name) {
  return mod ? reinterpret_cast<void*>(GetProcAddress(mod, name)) : nullptr;
}

bool PatchPointer(void** slot, void* newVal, void** oldVal) {
  if (!slot || !IsReadable(slot, sizeof(void*))) {
    return false;
  }
  DWORD oldProt = 0;
  if (!VirtualProtect(slot, sizeof(void*), PAGE_READWRITE, &oldProt)) {
    return false;
  }
  if (oldVal) {
    *oldVal = *slot;
  }
  *slot = newVal;
  VirtualProtect(slot, sizeof(void*), oldProt, &oldProt);
  return true;
}

void* ResolveJmpThunk(void* addr) {
  auto* p = static_cast<uint8_t*>(addr);
  for (int hop = 0; hop < 4 && p && IsReadable(p, 2); ++hop) {
    if (p[0] == 0xFF && p[1] == 0x25 && IsReadable(p, 6)) {
      int32_t disp = 0;
      std::memcpy(&disp, p + 2, sizeof(disp));
      auto** slot = reinterpret_cast<void**>(p + 6 + disp);
      if (!IsReadable(slot, sizeof(void*))) {
        break;
      }
      p = static_cast<uint8_t*>(*slot);
    } else if (p[0] == 0x48 && p[1] == 0xFF && p[2] == 0x25 &&
               IsReadable(p, 7)) {
      int32_t disp = 0;
      std::memcpy(&disp, p + 3, sizeof(disp));
      auto** slot = reinterpret_cast<void**>(p + 7 + disp);
      if (!IsReadable(slot, sizeof(void*))) {
        break;
      }
      p = static_cast<uint8_t*>(*slot);
    } else if (p[0] == 0xE9 && IsReadable(p, 5)) {
      int32_t rel = 0;
      std::memcpy(&rel, p + 1, sizeof(rel));
      p = p + 5 + rel;
    } else if (p[0] == 0xEB && IsReadable(p, 2)) {
      int8_t rel = static_cast<int8_t>(p[1]);
      p = p + 2 + rel;
    } else {
      break;
    }
  }
  return p;
}

bool HookVtableSlot(void* vtable, void* target, void* hook, void*** outSlot,
                    void** outOrig) {
  if (!vtable || !target || !hook) {
    return false;
  }
  auto entries = reinterpret_cast<void**>(vtable);
  for (int i = 0; i < 256; ++i) {
    if (!IsReadable(&entries[i], sizeof(void*))) {
      break;
    }
    void* entry = entries[i];
    if (entry == target || ResolveJmpThunk(entry) == target) {
      if (PatchPointer(&entries[i], hook, outOrig)) {
        *outSlot = &entries[i];
        LOG_INF("hooked QtGlRenderer Viewer vtable %p slot %d (orig=%p)", vtable,
                i, *outOrig);
        return true;
      }
      return false;
    }
  }
  return false;
}

bool HookIatEntry(HMODULE mod, const char* dllName, const char* funcName,
                  void* hook, void*** outSlot, void** outOrig) {
  if (!mod) {
    return false;
  }
  auto base = reinterpret_cast<uint8_t*>(mod);
  auto dos = reinterpret_cast<IMAGE_DOS_HEADER*>(base);
  if (dos->e_magic != IMAGE_DOS_SIGNATURE) {
    return false;
  }
  auto nt = reinterpret_cast<IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
  if (nt->Signature != IMAGE_NT_SIGNATURE) {
    return false;
  }
  const auto& dir =
      nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_IMPORT];
  if (dir.VirtualAddress == 0) {
    return false;
  }
  auto desc =
      reinterpret_cast<IMAGE_IMPORT_DESCRIPTOR*>(base + dir.VirtualAddress);
  for (; desc->Name != 0; ++desc) {
    const char* name = reinterpret_cast<const char*>(base + desc->Name);
    if (_stricmp(name, dllName) != 0) {
      continue;
    }
    auto thunk = reinterpret_cast<IMAGE_THUNK_DATA*>(
        base + (desc->OriginalFirstThunk ? desc->OriginalFirstThunk
                                         : desc->FirstThunk));
    auto iat = reinterpret_cast<IMAGE_THUNK_DATA*>(base + desc->FirstThunk);
    for (; thunk->u1.Function != 0; ++thunk, ++iat) {
      if (IMAGE_SNAP_BY_ORDINAL(thunk->u1.Ordinal)) {
        continue;
      }
      auto imp =
          reinterpret_cast<IMAGE_IMPORT_BY_NAME*>(base + thunk->u1.AddressOfData);
      if (std::strcmp(reinterpret_cast<const char*>(imp->Name), funcName) !=
          0) {
        continue;
      }
      if (PatchPointer(reinterpret_cast<void**>(&iat->u1.Function), hook,
                       outOrig)) {
        *outSlot = reinterpret_cast<void**>(&iat->u1.Function);
        LOG_INF("hooked IAT %s!%s at %p (orig=%p)", dllName, funcName,
                *outSlot, *outOrig);
        return true;
      }
      return false;
    }
  }
  return false;
}

using QObjInheritsFn = bool(__fastcall*)(const void*, const char*);
using QAppAllWidgetsFn = void(__fastcall*)(void* qlistOut);
using QAppActiveWindowFn = void*(__fastcall*)();
using QWidgetBoolFn = bool(__fastcall*)(const void* widget);
using QWidgetPtrFn = void*(__fastcall*)(const void* widget);
using QArrayDataDeallocFn = void(__fastcall*)(void* data, intptr_t objSize,
                                              intptr_t align);

constexpr UINT_PTR kGuiTimerId = 0x6D0F6D0F;

VOID CALLBACK GuiTimerProc(HWND, UINT, UINT_PTR, DWORD) {
  RendererBridge::Get().OnGuiTimer();
}

extern "C" void __fastcall ViewerFrameHookProc(void* viewer) {
  RendererBridge::Get().OnViewerFrame(viewer);
}

}  // namespace

RendererBridge& RendererBridge::Get() {
  static RendererBridge instance;
  return instance;
}

bool RendererBridge::Initialize(const std::atomic<bool>& stopFlag, int waitMs) {
  const unsigned long long start = GetTickCount64();
  while (!stopFlag.load(std::memory_order_acquire)) {
    sceneDll_ = GetModuleHandleW(L"SceneRenderer.dll");
    qtglDll_ = GetModuleHandleW(L"QtGlRenderer.dll");
    uiDll_ = GetModuleHandleW(L"userinterface_b.dll");
    if (sceneDll_ && qtglDll_) {
      break;
    }
    if (static_cast<int>(GetTickCount64() - start) >= waitMs) {
      break;
    }
    Sleep(100);
  }
  if (!sceneDll_ || !qtglDll_) {
    LOG_ERR("SceneRenderer.dll (%p) or QtGlRenderer.dll (%p) not loaded",
            sceneDll_, qtglDll_);
    return false;
  }

  if (!ResolveSymbols()) {
    return false;
  }
  ProbeOffsets();
  if (!InstallHooks()) {
    return false;
  }
  return true;
}

void RendererBridge::EnsureGuiTimer(HWND mainHwnd) {
  if (!mainHwnd || guiTimerInstalled_.load(std::memory_order_acquire)) {
    return;
  }
  if (SetTimer(mainHwnd, kGuiTimerId, 100, &GuiTimerProc) != 0) {
    guiTimerHwnd_ = mainHwnd;
    guiTimerInstalled_.store(true, std::memory_order_release);
    LOG_INF("installed GUI-thread multi-pane timer on hwnd=%p", mainHwnd);
  }
}

bool RendererBridge::IsQtGlWidget(const void* widget) const {
  if (!widget || !IsReadable(widget, sizeof(void*))) {
    return false;
  }
  void* vt = *reinterpret_cast<void* const*>(widget);
  if (qtglQObjVtable_ && vt == qtglQObjVtable_) {
    return true;
  }
  if (fnQObjInherits_ &&
      reinterpret_cast<QObjInheritsFn>(fnQObjInherits_)(widget,
                                                        "sr::QtGlRenderer")) {
    return true;
  }
  return false;
}

bool RendererBridge::EnsureViewerVtableHooked(void* viewer) {
  if (!viewer || !IsReadable(viewer, sizeof(void*)) || !fnViewerFrame_) {
    return false;
  }
  void* vt = *reinterpret_cast<void* const*>(viewer);
  if (!vt) {
    return false;
  }
  std::lock_guard<std::mutex> lock(hookMutex_);
  for (const auto& h : hookedVtables_) {
    if (h.vtable == vt) {
      return true;
    }
  }
  void** slot = nullptr;
  void* orig = nullptr;
  if (HookVtableSlot(vt, fnViewerFrame_,
                     reinterpret_cast<void*>(&ViewerFrameHookProc), &slot,
                     &orig)) {
    hookedVtables_.push_back({vt, slot, orig});
    return true;
  }
  return false;
}

void RendererBridge::OnGuiTimer() {
  if (!hooksInstalled_.load(std::memory_order_acquire)) {
    return;
  }
  inGuiTimerCount_.fetch_add(1, std::memory_order_acq_rel);

  if (fnQAppAllWidgets_ && fnQWidgetIsVisible_) {
    unsigned char qlistBuf[64]{};
    reinterpret_cast<QAppAllWidgetsFn>(fnQAppAllWidgets_)(qlistBuf);
    auto* header = reinterpret_cast<uintptr_t*>(qlistBuf);
    void* arrayData = reinterpret_cast<void*>(header[0]);
    auto* elements = reinterpret_cast<uint8_t*>(header[1]);
    const auto count = static_cast<intptr_t>(header[2]);

    void* activeWin =
        fnQAppActiveWindow_
            ? reinterpret_cast<QAppActiveWindowFn>(fnQAppActiveWindow_)()
            : nullptr;

    struct Candidate {
      void* widget = nullptr;
      void* viewer = nullptr;
      int w = 0;
      int h = 0;
      int area = 0;
      bool hasModel = false;
      bool inActiveWin = false;
      void* model = nullptr;
    };
    std::vector<Candidate> visible;
    void* hoveredViewer = nullptr;

    if (elements && count > 0 && count < 200000) {
      // 1. Find all visible QtGlRenderer panes (and ensure any subclass vtable
      //    such as DpiAwareQtGlRenderer is hooked) + find hovered widget.
      for (intptr_t i = 0; i < count; ++i) {
        void* widget = nullptr;
        std::memcpy(&widget, elements + i * sizeof(void*), sizeof(widget));
        if (!widget || !IsReadable(widget, sizeof(void*))) {
          continue;
        }

        // Check hover (walks up parentWidget() so child overlays inside a
        // Merge pane still resolve to their enclosing QtGlRenderer pane).
        if (!hoveredViewer && fnQWidgetUnderMouse_ &&
            reinterpret_cast<QWidgetBoolFn>(fnQWidgetUnderMouse_)(widget)) {
          void* p = widget;
          for (int depth = 0; depth < 16 && p; ++depth) {
            if (IsQtGlWidget(p) &&
                reinterpret_cast<QWidgetBoolFn>(fnQWidgetIsVisible_)(p)) {
              void* v = static_cast<uint8_t*>(p) + offsets_.qtglViewerOffset;
              if (IsQtGlViewer(v)) {
                hoveredViewer = v;
              }
              break;
            }
            p = fnQWidgetParent_
                    ? reinterpret_cast<QWidgetPtrFn>(fnQWidgetParent_)(p)
                    : nullptr;
          }
        }

        if (!IsQtGlWidget(widget)) {
          continue;
        }
        if (!reinterpret_cast<QWidgetBoolFn>(fnQWidgetIsVisible_)(widget)) {
          continue;
        }
        void* viewer =
            static_cast<uint8_t*>(widget) + offsets_.qtglViewerOffset;
        if (!IsQtGlViewer(viewer)) {
          continue;
        }
        EnsureViewerVtableHooked(viewer);

        int32_t vp[4]{};
        reinterpret_cast<ViewerGetViewPortFn>(fnViewerGetViewPort_)(viewer, vp);
        if (vp[2] < 100 || vp[3] < 100 || vp[2] > 16384 || vp[3] > 16384) {
          continue;
        }
        void* cam = *reinterpret_cast<void* const*>(
            static_cast<const uint8_t*>(viewer) + offsets_.viewerCameraOffset);
        if (!IsOrthoCamera(cam) && !IsPerspCamera(cam)) {
          continue;
        }
        void* model = *reinterpret_cast<void* const*>(
            static_cast<const uint8_t*>(viewer) + offsets_.viewerModelOffset);
        void* topWin =
            fnQWidgetWindow_
                ? reinterpret_cast<QWidgetPtrFn>(fnQWidgetWindow_)(widget)
                : nullptr;

        Candidate cand{};
        cand.widget = widget;
        cand.viewer = viewer;
        cand.w = vp[2];
        cand.h = vp[3];
        cand.area = vp[2] * vp[3];
        cand.hasModel = (model != nullptr);
        cand.inActiveWin = (activeWin != nullptr && topWin == activeWin);
        cand.model = model;
        visible.push_back(cand);
      }
    }

    // Free Qt6 QList<QWidget*> buffer cleanly (zero leak).
    if (arrayData && fnQArrayDataDeallocate_) {
      if (InterlockedDecrement(reinterpret_cast<volatile LONG*>(arrayData)) ==
          0) {
        reinterpret_cast<QArrayDataDeallocFn>(fnQArrayDataDeallocate_)(
            arrayData, sizeof(void*), alignof(void*));
      }
    }

    if (!visible.empty()) {
      void* cur = activeViewer_.load(std::memory_order_acquire);
      const Candidate* best = nullptr;
      const char* reason = "largest";

      // Tier 1: visible pane currently under the mouse cursor
      if (hoveredViewer) {
        for (const auto& c : visible) {
          if (c.viewer == hoveredViewer) {
            best = &c;
            reason = "hover";
            break;
          }
        }
      }

      // Tier 2: keep current activeViewer_ if still visible in activeWindow
      if (!best && cur) {
        for (const auto& c : visible) {
          if (c.viewer == cur && (c.inActiveWin || activeWin == nullptr)) {
            best = &c;
            reason = "sticky";
            break;
          }
        }
      }

      // Tier 3: best visible pane in activeWindow (hasModel -> largest area)
      if (!best && activeWin) {
        for (const auto& c : visible) {
          if (!c.inActiveWin) continue;
          if (!best || (c.hasModel && !best->hasModel) ||
              (c.hasModel == best->hasModel && c.area > best->area)) {
            best = &c;
            reason = "active_window";
          }
        }
      }

      // Tier 4: best visible pane in any window
      if (!best) {
        for (const auto& c : visible) {
          if (!best || (c.hasModel && !best->hasModel) ||
              (c.hasModel == best->hasModel && c.area > best->area)) {
            best = &c;
            reason = "visible_fallback";
          }
        }
      }

      if (best && best->viewer != cur) {
        activeViewer_.store(best->viewer, std::memory_order_release);
        activeArea_.store(best->area, std::memory_order_release);
        activeHasModel_.store(best->hasModel, std::memory_order_release);
        LOG_INF(
            "switched active QtGlRenderer viewer=%p reason=%s panes=%zu "
            "vp=%dx%d model=%p",
            best->viewer, reason, visible.size(), best->w, best->h,
            best->model);

        CameraSnapshot snap{};
        if (ReadLiveCamera(best->viewer, snap)) {
          std::lock_guard<std::mutex> lock(stateMutex_);
          pending_.valid = false;
          snap.seq = snapshot_.seq + 1;
          snapshot_ = snap;
        }
        if (fnQtRefresh_) {
          reinterpret_cast<QtRefreshFn>(fnQtRefresh_)(best->viewer);
        }
      }
    }
  }

  inGuiTimerCount_.fetch_sub(1, std::memory_order_acq_rel);
}

void RendererBridge::WakeRenderers() {
  if (!fnQtRefresh_ || !FindMainWindowByPid(GetCurrentProcessId())) {
    return;
  }
  if (!fnQAppAllWidgets_) {
    return;
  }
  unsigned char qlistBuf[64]{};
  reinterpret_cast<QAppAllWidgetsFn>(fnQAppAllWidgets_)(qlistBuf);
  auto* header = reinterpret_cast<uintptr_t*>(qlistBuf);
  void* arrayData = reinterpret_cast<void*>(header[0]);
  auto* elements = reinterpret_cast<uint8_t*>(header[1]);
  const auto count = static_cast<intptr_t>(header[2]);
  int woken = 0;
  if (elements && count > 0 && count < 200000) {
    for (intptr_t i = 0; i < count; ++i) {
      void* widget = nullptr;
      std::memcpy(&widget, elements + i * sizeof(void*), sizeof(widget));
      if (!IsReadable(widget, offsets_.qtglViewerOffset + sizeof(void*))) {
        continue;
      }
      if (IsQtGlWidget(widget)) {
        void* viewer =
            static_cast<uint8_t*>(widget) + offsets_.qtglViewerOffset;
        if (IsQtGlViewer(viewer)) {
          EnsureViewerVtableHooked(viewer);
          reinterpret_cast<QtRefreshFn>(fnQtRefresh_)(viewer);
          ++woken;
        }
      }
    }
  }
  if (arrayData && fnQArrayDataDeallocate_) {
    if (InterlockedDecrement(reinterpret_cast<volatile LONG*>(arrayData)) ==
        0) {
      reinterpret_cast<QArrayDataDeallocFn>(fnQArrayDataDeallocate_)(
          arrayData, sizeof(void*), alignof(void*));
    }
  }
  LOG_DBG("WakeRenderers: signaled %d QtGlRenderer instance(s)", woken);
}

bool RendererBridge::ResolveSymbols() {
  qtglViewerVtable_ =
      ResolveProc(qtglDll_, "??_7QtGlRenderer@sr@@6BViewer@1@@");
  qtglQObjVtable_ =
      ResolveProc(qtglDll_, "??_7QtGlRenderer@sr@@6BQObject@@@");
  fnQtRefresh_ = ResolveProc(qtglDll_, "?Refresh@QtGlRenderer@sr@@UEAAXXZ");

  HMODULE qtCore = GetModuleHandleW(L"Qt6Core.dll");
  HMODULE qtWidgets = GetModuleHandleW(L"Qt6Widgets.dll");
  fnQObjInherits_ = ResolveProc(qtCore, "?inherits@QObject@@QEBA_NPEBD@Z");
  fnQArrayDataDeallocate_ =
      ResolveProc(qtCore, "?deallocate@QArrayData@@SAXPEAU1@_J1@Z");
  fnQAppAllWidgets_ = ResolveProc(
      qtWidgets, "?allWidgets@QApplication@@SA?AV?$QList@PEAVQWidget@@@@XZ");
  fnQAppActiveWindow_ =
      ResolveProc(qtWidgets, "?activeWindow@QApplication@@SAPEAVQWidget@@XZ");
  fnQWidgetIsVisible_ = ResolveProc(qtWidgets, "?isVisible@QWidget@@QEBA_NXZ");
  fnQWidgetUnderMouse_ =
      ResolveProc(qtWidgets, "?underMouse@QWidget@@QEBA_NXZ");
  fnQWidgetWindow_ = ResolveProc(qtWidgets, "?window@QWidget@@QEBAPEAV1@XZ");
  fnQWidgetParent_ =
      ResolveProc(qtWidgets, "?parentWidget@QWidget@@QEBAPEAV1@XZ");

  orthoVtableObj_ =
      ResolveProc(sceneDll_, "??_7OrthographicCamera@sr@@6BObject@1@@");
  orthoVtableEv_ = ResolveProc(
      sceneDll_, "??_7OrthographicCamera@sr@@6B?$EventHandler@VViewer@sr@@@1@@");
  perspVtableObj_ =
      ResolveProc(sceneDll_, "??_7PerspectiveCamera@sr@@6BObject@1@@");
  perspVtableEv_ = ResolveProc(
      sceneDll_, "??_7PerspectiveCamera@sr@@6B?$EventHandler@VViewer@sr@@@1@@");

  fnViewerFrame_ = ResolveProc(sceneDll_, "?Frame@Viewer@sr@@UEAAXXZ");
  fnViewerGetViewPort_ =
      ResolveProc(sceneDll_, "?GetViewPort@Viewer@sr@@QEAA?AUViewPort@2@XZ");
  fnViewerGetFrameCount_ =
      ResolveProc(sceneDll_, "?GetFrameCount@Viewer@sr@@QEAAHXZ");
  fnViewerGetCamera_ = ResolveProc(
      sceneDll_, "?GetCamera@Viewer@sr@@QEBA?AV?$SharedPtr@VCamera@sr@@@2@XZ");
  fnViewerGetSceneData_ = ResolveProc(
      sceneDll_,
      "?GetSceneData@Viewer@sr@@QEBA?AV?$SharedPtr@VModel@sr@@@2@XZ");
  fnModelGetBBox_ = ResolveProc(
      sceneDll_, "?GetBoundingBox@Model@sr@@QEAA?AVBoundingBox_AABB@2@XZ");

  fnOrthoGetMatrix_ = ResolveProc(
      sceneDll_, "?GetMatrix@OrthographicCamera@sr@@UEAA?AVMatrix4X4d@2@XZ");
  fnOrthoGetTranslate_ = ResolveProc(
      sceneDll_,
      "?GetTranslate@OrthographicCamera@sr@@QEAA?AV?$Vector3@N@2@XZ");
  fnOrthoGetRotate_ = ResolveProc(
      sceneDll_, "?GetRotate@OrthographicCamera@sr@@QEAA?AVQuat@2@XZ");
  fnOrthoSetTranslate_ = ResolveProc(
      sceneDll_, "?SetTranslate@OrthographicCamera@sr@@QEAAXV?$Vector3@N@2@@Z");
  fnOrthoSetRotate_ = ResolveProc(
      sceneDll_, "?SetRotate@OrthographicCamera@sr@@QEAAXVQuat@2@@Z");
  fnOrthoBestView_ =
      ResolveProc(sceneDll_, "?BestView@OrthographicCamera@sr@@UEAAXM@Z");

  fnPerspGetFovY_ =
      ResolveProc(sceneDll_, "?GetFovY@PerspectiveCamera@sr@@QEBANXZ");
  fnPerspGetNearZ_ =
      ResolveProc(sceneDll_, "?GetNearZ@PerspectiveCamera@sr@@QEBANXZ");
  fnPerspGetFarZ_ =
      ResolveProc(sceneDll_, "?GetFarZ@PerspectiveCamera@sr@@QEBANXZ");
  fnPerspGetTranslate_ = ResolveProc(
      sceneDll_,
      "?GetTranslate@PerspectiveCamera@sr@@QEBA?AV?$Vector3@N@2@XZ");
  fnPerspGetRotate_ = ResolveProc(
      sceneDll_, "?GetRotate@PerspectiveCamera@sr@@QEBA?AVQuat@2@XZ");
  fnPerspSetMatrix_ = ResolveProc(
      sceneDll_, "?SetMatrix@PerspectiveCamera@sr@@UEAAXAEBVMatrix4X4d@2@@Z");
  fnPerspSetFovY_ =
      ResolveProc(sceneDll_, "?SetFovY@PerspectiveCamera@sr@@QEAAXN@Z");
  fnPerspResetView_ =
      ResolveProc(sceneDll_, "?ResetView@PerspectiveCamera@sr@@UEAAXXZ");

  LOG_INF(
      "resolved: qtglVt=%p refresh=%p frame=%p vp=%p fc=%p bbox=%p "
      "orthoSetT=%p orthoSetR=%p perspSetM=%p",
      qtglViewerVtable_, fnQtRefresh_, fnViewerFrame_, fnViewerGetViewPort_,
      fnViewerGetFrameCount_, fnModelGetBBox_, fnOrthoSetTranslate_,
      fnOrthoSetRotate_, fnPerspSetMatrix_);

  if (!qtglViewerVtable_ || !fnQtRefresh_ || !fnViewerFrame_ ||
      !fnViewerGetViewPort_ || !orthoVtableObj_ || !fnOrthoSetTranslate_ ||
      !fnOrthoSetRotate_) {
    LOG_ERR("missing critical SceneRenderer/QtGlRenderer exports");
    return false;
  }
  return true;
}

void RendererBridge::ProbeOffsets() {
  offsets_ = RendererOffsets{};

  bool pQtglViewer = false;
  bool pRefreshSlot = false;
  bool pViewerCam = false;
  bool pViewerModel = false;
  bool pOrthoScale = false;
  bool pOrthoT = false;
  bool pOrthoR = false;
  bool pOrthoLock = false;
  bool pPerspLock = false;

  if (qtglViewerVtable_ && IsReadable(qtglViewerVtable_, sizeof(void*))) {
    void* slot0 = *reinterpret_cast<void* const*>(qtglViewerVtable_);
    if (slot0 && IsReadable(slot0, 16)) {
      pQtglViewer = ProbeSubRcxImm(static_cast<const uint8_t*>(slot0), 16, 0x10,
                                   0x400, offsets_.qtglViewerOffset);
    }
  }

  if (qtglViewerVtable_ && fnQtRefresh_) {
    auto* entries = reinterpret_cast<void* const*>(qtglViewerVtable_);
    for (int i = 0; i < 128; ++i) {
      if (!IsReadable(&entries[i], sizeof(void*))) break;
      if (entries[i] == fnQtRefresh_ ||
          ResolveJmpThunk(entries[i]) == fnQtRefresh_) {
        offsets_.qtglRefreshSlot = i;
        pRefreshSlot = true;
        break;
      }
    }
  }

  if (fnViewerGetCamera_ && IsReadable(fnViewerGetCamera_, 0x90)) {
    pViewerCam = ProbeSharedPtrGetterOffset(
        static_cast<const uint8_t*>(fnViewerGetCamera_), 0x90, 0x40, 0x800,
        offsets_.viewerCameraOffset);
  }

  if (fnViewerGetSceneData_ && IsReadable(fnViewerGetSceneData_, 0x90)) {
    pViewerModel = ProbeSharedPtrGetterOffset(
        static_cast<const uint8_t*>(fnViewerGetSceneData_), 0x90, 0x40, 0x800,
        offsets_.viewerModelOffset);
  }

  if (fnOrthoGetMatrix_ && IsReadable(fnOrthoGetMatrix_, 0x100)) {
    pOrthoScale = ProbeMovsdFromReg(
        static_cast<const uint8_t*>(fnOrthoGetMatrix_), 0x100, 0x08, 0x200,
        offsets_.orthoScaleOffset);
  }

  if (fnOrthoGetTranslate_ && IsReadable(fnOrthoGetTranslate_, 0x20)) {
    pOrthoT = ProbeMovupsXmm0Rcx(
        static_cast<const uint8_t*>(fnOrthoGetTranslate_), 0x20, 0x08, 0x400,
        offsets_.orthoTranslateOffset);
    if (pOrthoT) {
      offsets_.orthoTranslateMirror1 = offsets_.orthoTranslateOffset + 0x18;
      offsets_.orthoTranslateMirror2 = offsets_.orthoTranslateOffset + 0x30;
    }
  }

  if (fnOrthoGetRotate_ && IsReadable(fnOrthoGetRotate_, 0x20)) {
    pOrthoR = ProbeMovupsXmm0Rcx(
        static_cast<const uint8_t*>(fnOrthoGetRotate_), 0x20, 0x08, 0x400,
        offsets_.orthoRotateOffset);
    if (pOrthoR) {
      offsets_.orthoRotateDragCopy = offsets_.orthoRotateOffset + 0x20;
    }
  }

  if (fnOrthoSetTranslate_ && IsReadable(fnOrthoSetTranslate_, 0x30)) {
    pOrthoLock = ProbeCmpByteRcxZero(
        static_cast<const uint8_t*>(fnOrthoSetTranslate_), 0x30, 0x40, 0x800,
        offsets_.orthoLockedOffset);
  }

  if (fnPerspSetMatrix_ && IsReadable(fnPerspSetMatrix_, 0x40)) {
    pPerspLock = ProbeCmpByteRcxZero(
        static_cast<const uint8_t*>(fnPerspSetMatrix_), 0x40, 0x40, 0x800,
        offsets_.perspLockedOffset);
  }

  LOG_INF(
      "offsets: qtglViewer=0x%zx(%c) refreshSlot=%d(%c) viewerCam=0x%zx(%c) "
      "viewerModel=0x%zx(%c) orthoScale=0x%zx(%c) orthoT=0x%zx(%c) "
      "orthoR=0x%zx(%c) orthoLock=0x%zx(%c) perspLock=0x%zx(%c)",
      offsets_.qtglViewerOffset, pQtglViewer ? 'P' : 'F',
      offsets_.qtglRefreshSlot, pRefreshSlot ? 'P' : 'F',
      offsets_.viewerCameraOffset, pViewerCam ? 'P' : 'F',
      offsets_.viewerModelOffset, pViewerModel ? 'P' : 'F',
      offsets_.orthoScaleOffset, pOrthoScale ? 'P' : 'F',
      offsets_.orthoTranslateOffset, pOrthoT ? 'P' : 'F',
      offsets_.orthoRotateOffset, pOrthoR ? 'P' : 'F',
      offsets_.orthoLockedOffset, pOrthoLock ? 'P' : 'F',
      offsets_.perspLockedOffset, pPerspLock ? 'P' : 'F');
}

bool RendererBridge::InstallHooks() {
  void** slot = nullptr;
  void* orig = nullptr;
  const bool vtOk = HookVtableSlot(
      qtglViewerVtable_, fnViewerFrame_,
      reinterpret_cast<void*>(&ViewerFrameHookProc), &slot, &orig);
  if (vtOk) {
    std::lock_guard<std::mutex> lock(hookMutex_);
    hookedVtables_.push_back({qtglViewerVtable_, slot, orig});
  }
  bool iatOk = false;
  if (uiDll_) {
    iatOk = HookIatEntry(uiDll_, "SceneRenderer.dll", "?Frame@Viewer@sr@@UEAAXXZ",
                         reinterpret_cast<void*>(&ViewerFrameHookProc),
                         &iatFrameSlot_, &iatFrameOrig_);
  }
  hooksInstalled_.store(vtOk || iatOk, std::memory_order_release);
  if (!hooksInstalled_.load()) {
    LOG_ERR("failed to hook Viewer::Frame (vt=%d iat=%d)", vtOk ? 1 : 0,
            iatOk ? 1 : 0);
    return false;
  }
  return true;
}

void RendererBridge::UninstallHooks() {
  hooksInstalled_.store(false, std::memory_order_release);
  if (guiTimerInstalled_.exchange(false, std::memory_order_acq_rel) &&
      guiTimerHwnd_) {
    KillTimer(guiTimerHwnd_, kGuiTimerId);
    guiTimerHwnd_ = nullptr;
  }
  for (int i = 0;
       i < 200 && inGuiTimerCount_.load(std::memory_order_acquire) > 0; ++i) {
    Sleep(5);
  }
  {
    std::lock_guard<std::mutex> lock(hookMutex_);
    for (auto& h : hookedVtables_) {
      if (h.slot && h.orig) {
        PatchPointer(h.slot, h.orig, nullptr);
      }
    }
    hookedVtables_.clear();
  }
  if (iatFrameSlot_ && iatFrameOrig_) {
    PatchPointer(iatFrameSlot_, iatFrameOrig_, nullptr);
    iatFrameSlot_ = nullptr;
    iatFrameOrig_ = nullptr;
  }
  for (int i = 0; i < 200 && inHookCount_.load(std::memory_order_acquire) > 0;
       ++i) {
    Sleep(5);
  }
}

void RendererBridge::Shutdown() {
  UninstallHooks();
  activeViewer_.store(nullptr, std::memory_order_release);
  activeArea_.store(0, std::memory_order_release);
  activeHasModel_.store(false, std::memory_order_release);
  std::lock_guard<std::mutex> lock(stateMutex_);
  snapshot_ = {};
  pending_ = {};
}

bool RendererBridge::IsQtGlViewer(const void* viewer) const {
  if (!viewer || !IsReadable(viewer, sizeof(void*))) {
    return false;
  }
  const void* vt = *reinterpret_cast<void* const*>(viewer);
  if (vt == qtglViewerVtable_) {
    return true;
  }
  if (!fnQtRefresh_) {
    return false;
  }
  auto* entries = reinterpret_cast<void* const*>(vt);
  if (offsets_.qtglRefreshSlot >= 0 &&
      IsReadable(&entries[offsets_.qtglRefreshSlot], sizeof(void*))) {
    void* slot = entries[offsets_.qtglRefreshSlot];
    if (slot == fnQtRefresh_ || ResolveJmpThunk(slot) == fnQtRefresh_) {
      return true;
    }
  }
  for (int i = 0; i < 64; ++i) {
    if (!IsReadable(&entries[i], sizeof(void*))) break;
    if (entries[i] == fnQtRefresh_ ||
        ResolveJmpThunk(entries[i]) == fnQtRefresh_) {
      return true;
    }
  }
  return false;
}

bool RendererBridge::IsOrthoCamera(const void* cam) const {
  if (!IsReadable(cam, sizeof(void*))) {
    return false;
  }
  const void* vt = *reinterpret_cast<void* const*>(cam);
  return vt == orthoVtableObj_ || vt == orthoVtableEv_;
}

bool RendererBridge::IsPerspCamera(const void* cam) const {
  if (!IsReadable(cam, sizeof(void*))) {
    return false;
  }
  const void* vt = *reinterpret_cast<void* const*>(cam);
  return vt == perspVtableObj_ || vt == perspVtableEv_;
}

bool RendererBridge::ReadLiveCamera(void* viewer, CameraSnapshot& out) const {
  if (!viewer || !IsReadable(viewer, 0x300)) {
    return false;
  }
  int32_t vp[4]{};
  reinterpret_cast<ViewerGetViewPortFn>(fnViewerGetViewPort_)(viewer, vp);
  const int w = vp[2];
  const int h = vp[3];
  if (w < 100 || h < 100 || w > 16384 || h > 16384) {
    return false;
  }

  void* cam =
      *reinterpret_cast<void* const*>(static_cast<const uint8_t*>(viewer) +
                                      offsets_.viewerCameraOffset);
  const bool isOrtho = IsOrthoCamera(cam);
  const bool isPersp = !isOrtho && IsPerspCamera(cam);
  if (!isOrtho && !isPersp) {
    return false;
  }

  out.valid = true;
  out.isPerspective = isPersp;
  out.viewW = w;
  out.viewH = h;
  out.frameCount =
      fnViewerGetFrameCount_
          ? reinterpret_cast<ViewerGetFrameCountFn>(fnViewerGetFrameCount_)(
                viewer)
          : 0;

  if (isOrtho) {
    const auto* c = static_cast<const uint8_t*>(cam);
    if (!IsReadable(c, offsets_.orthoLockedOffset + 1)) {
      return false;
    }
    std::memcpy(&out.ortho.scale, c + offsets_.orthoScaleOffset,
                sizeof(double));
    double t[3]{};
    double r[4]{};
    if (fnOrthoGetTranslate_) {
      reinterpret_cast<OrthoGetTranslateFn>(fnOrthoGetTranslate_)(cam, t);
    } else {
      std::memcpy(t, c + offsets_.orthoTranslateOffset, sizeof(t));
    }
    if (fnOrthoGetRotate_) {
      reinterpret_cast<OrthoGetRotateFn>(fnOrthoGetRotate_)(cam, r);
    } else {
      std::memcpy(r, c + offsets_.orthoRotateOffset, sizeof(r));
    }
    out.ortho.translate = {t[0], t[1], t[2]};
    out.ortho.rotate = {r[0], r[1], r[2], r[3]};
    out.locked = (*(c + offsets_.orthoLockedOffset) != 0);
  } else {
    const auto* c = static_cast<const uint8_t*>(cam);
    if (!IsReadable(c, offsets_.perspLockedOffset + 1)) {
      return false;
    }
    out.persp.fovYDeg =
        fnPerspGetFovY_
            ? reinterpret_cast<PerspGetDoubleFn>(fnPerspGetFovY_)(cam)
            : *reinterpret_cast<const double*>(c + offsets_.perspFovYOffset);
    out.persp.nearZ =
        fnPerspGetNearZ_
            ? reinterpret_cast<PerspGetDoubleFn>(fnPerspGetNearZ_)(cam)
            : *reinterpret_cast<const double*>(c + offsets_.perspNearZOffset);
    out.persp.farZ =
        fnPerspGetFarZ_
            ? reinterpret_cast<PerspGetDoubleFn>(fnPerspGetFarZ_)(cam)
            : *reinterpret_cast<const double*>(c + offsets_.perspFarZOffset);
    double t[3]{};
    double r[4]{};
    if (fnPerspGetTranslate_) {
      reinterpret_cast<PerspGetTranslateFn>(fnPerspGetTranslate_)(cam, t);
    } else {
      std::memcpy(t, c + offsets_.perspTranslateOffset, sizeof(t));
    }
    if (fnPerspGetRotate_) {
      reinterpret_cast<PerspGetRotateFn>(fnPerspGetRotate_)(cam, r);
    } else {
      std::memcpy(r, c + offsets_.perspRotateOffset, sizeof(r));
    }
    out.persp.translate = {t[0], t[1], t[2]};
    out.persp.rotate = {r[0], r[1], r[2], r[3]};
    out.locked = (*(c + offsets_.perspLockedOffset) != 0);
  }

  // Read live Model bounding box if present.
  out.modelBBox = {};
  if (fnModelGetBBox_ && IsReadable(static_cast<const uint8_t*>(viewer) +
                                        offsets_.viewerModelOffset,
                                    sizeof(void*))) {
    void* model = *reinterpret_cast<void* const*>(
        static_cast<const uint8_t*>(viewer) + offsets_.viewerModelOffset);
    if (model && IsReadable(model, 0x120)) {
      alignas(16) float bboxBuf[16]{};
      reinterpret_cast<ModelGetBBoxFn>(fnModelGetBBox_)(model, bboxBuf);
      bool finite = true;
      for (int i = 0; i < 6; ++i) {
        if (!std::isfinite(bboxBuf[i])) {
          finite = false;
          break;
        }
      }
      if (finite && (bboxBuf[3] > bboxBuf[0] || bboxBuf[4] > bboxBuf[1] ||
                     bboxBuf[5] > bboxBuf[2])) {
        out.modelBBox.min = {bboxBuf[0], bboxBuf[1], bboxBuf[2]};
        out.modelBBox.max = {bboxBuf[3], bboxBuf[4], bboxBuf[5]};
        out.modelBBox.valid = true;
      }
    }
  }
  return true;
}

void RendererBridge::ApplyPendingToCamera(void* viewer, void* cam,
                                          const PendingCameraPose& pending) {
  (void)viewer;
  if (!cam) {
    return;
  }
  if (pending.requestBestView) {
    if (IsOrthoCamera(cam) && fnOrthoBestView_) {
      reinterpret_cast<OrthoBestViewFn>(fnOrthoBestView_)(cam,
                                                          pending.bestViewScale);
    } else if (IsPerspCamera(cam) && fnPerspResetView_) {
      reinterpret_cast<PerspResetViewFn>(fnPerspResetView_)(cam);
    }
    return;
  }

  if (!pending.isPerspective && IsOrthoCamera(cam)) {
    auto* c = static_cast<uint8_t*>(cam);
    if (*(c + offsets_.orthoLockedOffset) != 0) {
      return;
    }
    const double s =
        std::isfinite(pending.ortho.scale) && pending.ortho.scale > 1e-6
            ? pending.ortho.scale
            : 1.0;
    const double t[3] = {
        pending.ortho.translate.x,
        pending.ortho.translate.y,
        pending.ortho.translate.z,
    };
    const Quat q = NormalizeQuat(pending.ortho.rotate);
    const double r[4] = {q.x, q.y, q.z, q.w};

    std::memcpy(c + offsets_.orthoScaleOffset, &s, sizeof(double));
    std::memcpy(c + offsets_.orthoTranslateMirror1, t, sizeof(t));
    std::memcpy(c + offsets_.orthoTranslateMirror2, t, sizeof(t));
    std::memcpy(c + offsets_.orthoRotateDragCopy, r, sizeof(r));

    reinterpret_cast<OrthoSetTranslateFn>(fnOrthoSetTranslate_)(cam, t);
    reinterpret_cast<OrthoSetRotateFn>(fnOrthoSetRotate_)(cam, r);
  } else if (pending.isPerspective && IsPerspCamera(cam) && fnPerspSetMatrix_) {
    auto* c = static_cast<uint8_t*>(cam);
    if (*(c + offsets_.perspLockedOffset) != 0) {
      return;
    }
    Vec3 ex, ey, ez;
    QuatToBasis(pending.persp.rotate, ex, ey, ez);
    const Mat4 mat =
        BuildWorldToCameraMatrix(ex, ey, ez, pending.persp.translate);
    reinterpret_cast<PerspSetMatrixFn>(fnPerspSetMatrix_)(cam, mat.m);
    if (fnPerspSetFovY_ && std::isfinite(pending.persp.fovYDeg)) {
      reinterpret_cast<PerspSetFovYFn>(fnPerspSetFovY_)(
          cam, pending.persp.fovYDeg);
    }
  }
}

void RendererBridge::OnViewerFrame(void* viewer) {
  inHookCount_.fetch_add(1, std::memory_order_acq_rel);

  void* orig = fnViewerFrame_ ? fnViewerFrame_ : iatFrameOrig_;

  static std::atomic<int> diagCount{0};
  bool isActiveCandidate = false;
  if (viewer && IsReadable(viewer, 0x300)) {
    const void* vt = *reinterpret_cast<void* const*>(viewer);
    if (IsQtGlViewer(viewer)) {
      int32_t vp[4]{};
      reinterpret_cast<ViewerGetViewPortFn>(fnViewerGetViewPort_)(viewer, vp);
      const int area =
          (vp[2] >= 100 && vp[3] >= 100 && vp[2] <= 16384 && vp[3] <= 16384)
              ? vp[2] * vp[3]
              : 0;
      if (area > 0) {
        void* cam = *reinterpret_cast<void* const*>(
            static_cast<const uint8_t*>(viewer) + offsets_.viewerCameraOffset);
        if (IsOrthoCamera(cam) || IsPerspCamera(cam)) {
          void* model = *reinterpret_cast<void* const*>(
              static_cast<const uint8_t*>(viewer) + offsets_.viewerModelOffset);
          const bool hasModel = (model != nullptr);
          void* cur = activeViewer_.load(std::memory_order_acquire);
          const bool guiTimerActive =
              guiTimerInstalled_.load(std::memory_order_acquire);
          const int curArea = activeArea_.load(std::memory_order_acquire);
          const bool curHasModel =
              activeHasModel_.load(std::memory_order_acquire);
          // Once the GUI-thread multi-pane timer is installed, let it govern
          // activeViewer_ via visibility + hover + activeWindow so smaller
          // Merge/Align panes are never hijacked by the hidden main viewport.
          const bool promote =
              (cur == nullptr) || (viewer == cur) ||
              (!guiTimerActive &&
               ((hasModel && !curHasModel) ||
                (hasModel == curHasModel && area > curArea)));
          if (promote) {
            if (cur != viewer || hasModel != curHasModel) {
              activeViewer_.store(viewer, std::memory_order_release);
              activeArea_.store(area, std::memory_order_release);
              activeHasModel_.store(hasModel, std::memory_order_release);
              LOG_INF(
                  "active QtGlRenderer viewer=%p viewport=%dx%d cam=%p (%s) "
                  "model=%p",
                  viewer, vp[2], vp[3], cam,
                  IsOrthoCamera(cam) ? "ortho" : "persp", model);
            } else {
              activeArea_.store(area, std::memory_order_release);
            }
            isActiveCandidate = true;
          }
        } else if (diagCount.fetch_add(1, std::memory_order_relaxed) < 16) {
          void* camVt =
              (cam && IsReadable(cam, sizeof(void*)))
                  ? *reinterpret_cast<void* const*>(cam)
                  : nullptr;
          LOG_DBG(
              "OnViewerFrame diag: viewer=%p vt=%p vp=%dx%d cam=%p camVt=%p",
              viewer, vt, vp[2], vp[3], cam, camVt);
        }
      } else if (diagCount.fetch_add(1, std::memory_order_relaxed) < 16) {
        LOG_DBG("OnViewerFrame diag: viewer=%p vt=%p small vp=%dx%d", viewer,
                vt, vp[2], vp[3]);
      }
    } else if (diagCount.fetch_add(1, std::memory_order_relaxed) < 16) {
      LOG_DBG("OnViewerFrame diag: non-QtGl viewer=%p vt=%p", viewer, vt);
    }
  }

  if (isActiveCandidate) {
    PendingCameraPose pending{};
    {
      std::lock_guard<std::mutex> lock(stateMutex_);
      if (pending_.valid) {
        pending = pending_;
        pending_.valid = false;
      }
    }
    if (pending.valid) {
      void* cam = *reinterpret_cast<void* const*>(
          static_cast<const uint8_t*>(viewer) + offsets_.viewerCameraOffset);
      ApplyPendingToCamera(viewer, cam, pending);
    }
  }

  if (orig) {
    reinterpret_cast<ViewerFrameFn>(orig)(viewer);
  }

  if (isActiveCandidate) {
    CameraSnapshot snap{};
    if (ReadLiveCamera(viewer, snap)) {
      std::lock_guard<std::mutex> lock(stateMutex_);
      snap.seq = snapshot_.seq + 1;
      snapshot_ = snap;
    }
  }

  inHookCount_.fetch_sub(1, std::memory_order_acq_rel);
}

CameraSnapshot RendererBridge::GetSnapshot() const {
  std::lock_guard<std::mutex> lock(stateMutex_);
  return snapshot_;
}

bool RendererBridge::SubmitPendingPose(const PendingCameraPose& pose) {
  void* viewer = activeViewer_.load(std::memory_order_acquire);
  if (!viewer || !fnQtRefresh_) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(stateMutex_);
    pending_ = pose;
    pending_.valid = true;
  }
  reinterpret_cast<QtRefreshFn>(fnQtRefresh_)(viewer);
  return true;
}

bool RendererBridge::RequestBestView(float margin) {
  PendingCameraPose pose{};
  pose.valid = true;
  pose.requestBestView = true;
  pose.bestViewScale = margin;
  return SubmitPendingPose(pose);
}

bool RendererBridge::RequestRefresh() {
  void* viewer = activeViewer_.load(std::memory_order_acquire);
  if (!viewer || !fnQtRefresh_) {
    return false;
  }
  reinterpret_cast<QtRefreshFn>(fnQtRefresh_)(viewer);
  return true;
}

}  // namespace bambu6dof
