#include "renderer_bridge.h"

#include "common/log.h"
#include "common/win_util.h"

#include <windows.h>

#include <cmath>
#include <cstring>

namespace bambu6dof {

namespace {

// Verified offsets in SceneRenderer.dll (Bambu Scan 1.0.0.50)
constexpr size_t kViewerModelOffset = 0x188;   // SharedPtr<Model> ptr
constexpr size_t kViewerCameraOffset = 0x1E8;  // SharedPtr<Camera> ptr

constexpr size_t kOrthoScaleOffset = 0x18;
constexpr size_t kOrthoTranslateOffset = 0x30;
constexpr size_t kOrthoTranslateMirror1 = 0x48;
constexpr size_t kOrthoTranslateMirror2 = 0x60;
constexpr size_t kOrthoRotateOffset = 0x78;
constexpr size_t kOrthoRotateDragCopy = 0x98;
constexpr size_t kOrthoLockedOffset = 0x388;

constexpr size_t kPerspFovYOffset = 0x20;
constexpr size_t kPerspNearZOffset = 0x28;
constexpr size_t kPerspFarZOffset = 0x30;
constexpr size_t kPerspTranslateOffset = 0x50;
constexpr size_t kPerspRotateOffset = 0x98;
constexpr size_t kPerspLockedOffset = 0x198;

using ViewerFrameFn = void(__fastcall*)(void* viewer);
using ViewerGetViewPortFn = void*(__fastcall*)(void* viewer, int32_t out[4]);
using ViewerGetFrameCountFn = int(__fastcall*)(void* viewer);
using ModelGetBBoxFn = void*(__fastcall*)(void* model, float out[16]);
using QtRefreshFn = void(__fastcall*)(void* viewer);
using OrthoSetTranslateFn = void(__fastcall*)(void* cam, const double vec[3]);
using OrthoSetRotateFn = void(__fastcall*)(void* cam, const double quat[4]);
using OrthoBestViewFn = void(__fastcall*)(void* cam, float margin);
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
  if (!InstallHooks()) {
    return false;
  }
  return true;
}

void RendererBridge::WakeRenderers() {
  if (!fnQtRefresh_ || !FindMainWindowByPid(GetCurrentProcessId())) {
    return;
  }
  HMODULE qtWidgets = GetModuleHandleW(L"Qt6Widgets.dll");
  HMODULE qtCore = GetModuleHandleW(L"Qt6Core.dll");
  void* qtglQObjVt = ResolveProc(qtglDll_, "??_7QtGlRenderer@sr@@6BQObject@@@");
  void* fnAllWidgets = qtWidgets
      ? ResolveProc(qtWidgets, "?allWidgets@QApplication@@SA?AV?$QList@PEAVQWidget@@@@XZ")
      : nullptr;
  using QObjInheritsFn = bool(__fastcall*)(const void*, const char*);
  auto fnQObjInherits = qtCore
      ? reinterpret_cast<QObjInheritsFn>(
            ResolveProc(qtCore, "?inherits@QObject@@QEBA_NPEBD@Z"))
      : nullptr;
  if (fnAllWidgets && (qtglQObjVt || fnQObjInherits)) {
    unsigned char qlistBuf[64]{};
    using AllWidgetsFn = void(__fastcall*)(void*);
    reinterpret_cast<AllWidgetsFn>(fnAllWidgets)(qlistBuf);
    auto* header = reinterpret_cast<uintptr_t*>(qlistBuf);
    auto* elements = reinterpret_cast<uint8_t*>(header[1]);
    const auto count = static_cast<intptr_t>(header[2]);
    int woken = 0;
    if (elements && count > 0 && count < 200000) {
      for (intptr_t i = 0; i < count; ++i) {
        void* widget = nullptr;
        std::memcpy(&widget, elements + i * sizeof(void*), sizeof(widget));
        if (!IsReadable(widget, 0xB0)) {
          continue;
        }
        void* vt = *reinterpret_cast<void* const*>(widget);
        const bool isQtGl =
            (qtglQObjVt && vt == qtglQObjVt) ||
            (fnQObjInherits && fnQObjInherits(widget, "sr::QtGlRenderer"));
        if (isQtGl) {
          void* viewer = static_cast<uint8_t*>(widget) + 0xA8;
          if (IsQtGlViewer(viewer)) {
            reinterpret_cast<QtRefreshFn>(fnQtRefresh_)(viewer);
            ++woken;
          }
        }
      }
    }
    LOG_DBG("WakeRenderers: signaled %d QtGlRenderer instance(s)", woken);
  }
}

bool RendererBridge::ResolveSymbols() {
  qtglViewerVtable_ =
      ResolveProc(qtglDll_, "??_7QtGlRenderer@sr@@6BViewer@1@@");
  fnQtRefresh_ = ResolveProc(qtglDll_, "?Refresh@QtGlRenderer@sr@@UEAAXXZ");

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
  fnModelGetBBox_ =
      ResolveProc(sceneDll_, "?GetBoundingBox@Model@sr@@QEAA?AVBoundingBox_AABB@2@XZ");

  fnOrthoSetTranslate_ = ResolveProc(
      sceneDll_, "?SetTranslate@OrthographicCamera@sr@@QEAAXV?$Vector3@N@2@@Z");
  fnOrthoSetRotate_ = ResolveProc(
      sceneDll_, "?SetRotate@OrthographicCamera@sr@@QEAAXVQuat@2@@Z");
  fnOrthoBestView_ =
      ResolveProc(sceneDll_, "?BestView@OrthographicCamera@sr@@UEAAXM@Z");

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

bool RendererBridge::InstallHooks() {
  const bool vtOk = HookVtableSlot(
      qtglViewerVtable_, fnViewerFrame_,
      reinterpret_cast<void*>(&ViewerFrameHookProc), &vtableFrameSlot_,
      &vtableFrameOrig_);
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
  if (vtableFrameSlot_ && vtableFrameOrig_) {
    PatchPointer(vtableFrameSlot_, vtableFrameOrig_, nullptr);
    vtableFrameSlot_ = nullptr;
    vtableFrameOrig_ = nullptr;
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
  if (fnQtRefresh_ && IsReadable(vt, 36 * sizeof(void*))) {
    auto* entries = reinterpret_cast<void* const*>(vt);
    if (entries[35] == fnQtRefresh_ ||
        ResolveJmpThunk(entries[35]) == fnQtRefresh_) {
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
  if (w < 200 || h < 200 || w > 16384 || h > 16384) {
    return false;
  }

  void* cam =
      *reinterpret_cast<void* const*>(static_cast<const uint8_t*>(viewer) +
                                      kViewerCameraOffset);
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
    if (!IsReadable(c, 0x390)) {
      return false;
    }
    std::memcpy(&out.ortho.scale, c + kOrthoScaleOffset, sizeof(double));
    double t[3]{};
    double r[4]{};
    std::memcpy(t, c + kOrthoTranslateOffset, sizeof(t));
    std::memcpy(r, c + kOrthoRotateOffset, sizeof(r));
    out.ortho.translate = {t[0], t[1], t[2]};
    out.ortho.rotate = {r[0], r[1], r[2], r[3]};
    out.locked = (*(c + kOrthoLockedOffset) != 0);
  } else {
    const auto* c = static_cast<const uint8_t*>(cam);
    if (!IsReadable(c, 0x1A0)) {
      return false;
    }
    std::memcpy(&out.persp.fovYDeg, c + kPerspFovYOffset, sizeof(double));
    std::memcpy(&out.persp.nearZ, c + kPerspNearZOffset, sizeof(double));
    std::memcpy(&out.persp.farZ, c + kPerspFarZOffset, sizeof(double));
    double t[3]{};
    double r[4]{};
    std::memcpy(t, c + kPerspTranslateOffset, sizeof(t));
    std::memcpy(r, c + kPerspRotateOffset, sizeof(r));
    out.persp.translate = {t[0], t[1], t[2]};
    out.persp.rotate = {r[0], r[1], r[2], r[3]};
    out.locked = (*(c + kPerspLockedOffset) != 0);
  }

  // Read live Model bounding box if present.
  out.modelBBox = {};
  if (fnModelGetBBox_ && IsReadable(static_cast<const uint8_t*>(viewer) +
                                        kViewerModelOffset,
                                    sizeof(void*))) {
    void* model = *reinterpret_cast<void* const*>(
        static_cast<const uint8_t*>(viewer) + kViewerModelOffset);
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
    if (*(c + kOrthoLockedOffset) != 0) {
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

    std::memcpy(c + kOrthoScaleOffset, &s, sizeof(double));
    std::memcpy(c + kOrthoTranslateMirror1, t, sizeof(t));
    std::memcpy(c + kOrthoTranslateMirror2, t, sizeof(t));
    std::memcpy(c + kOrthoRotateDragCopy, r, sizeof(r));

    reinterpret_cast<OrthoSetTranslateFn>(fnOrthoSetTranslate_)(cam, t);
    reinterpret_cast<OrthoSetRotateFn>(fnOrthoSetRotate_)(cam, r);
  } else if (pending.isPerspective && IsPerspCamera(cam) && fnPerspSetMatrix_) {
    auto* c = static_cast<uint8_t*>(cam);
    if (*(c + kPerspLockedOffset) != 0) {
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

  void* orig = fnViewerFrame_
                   ? fnViewerFrame_
                   : (vtableFrameOrig_ ? vtableFrameOrig_ : iatFrameOrig_);

  static std::atomic<int> diagCount{0};
  bool isActiveCandidate = false;
  if (viewer && IsReadable(viewer, 0x300)) {
    const void* vt = *reinterpret_cast<void* const*>(viewer);
    if (IsQtGlViewer(viewer)) {
      int32_t vp[4]{};
      reinterpret_cast<ViewerGetViewPortFn>(fnViewerGetViewPort_)(viewer, vp);
      const int area =
          (vp[2] >= 200 && vp[3] >= 200 && vp[2] <= 16384 && vp[3] <= 16384)
              ? vp[2] * vp[3]
              : 0;
      if (area > 0) {
        void* cam = *reinterpret_cast<void* const*>(
            static_cast<const uint8_t*>(viewer) + kViewerCameraOffset);
        if (IsOrthoCamera(cam) || IsPerspCamera(cam)) {
          void* model = *reinterpret_cast<void* const*>(
              static_cast<const uint8_t*>(viewer) + kViewerModelOffset);
          const bool hasModel = (model != nullptr);
          void* cur = activeViewer_.load(std::memory_order_acquire);
          const int curArea = activeArea_.load(std::memory_order_acquire);
          const bool curHasModel =
              activeHasModel_.load(std::memory_order_acquire);
          if (cur == nullptr || viewer == cur ||
              (hasModel && !curHasModel) ||
              (hasModel == curHasModel && area > curArea)) {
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
          static_cast<const uint8_t*>(viewer) + kViewerCameraOffset);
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
