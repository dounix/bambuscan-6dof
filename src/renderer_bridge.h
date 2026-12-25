#pragma once

#include "camera_math.h"

#include <windows.h>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

namespace bambu6dof {

struct CameraSnapshot {
  bool valid = false;
  bool isPerspective = false;
  bool locked = false;
  int viewW = 1440;
  int viewH = 900;
  int frameCount = 0;
  OrthoState ortho{};
  PerspState persp{};
  BBox modelBBox{};
  uint64_t seq = 0;
};

struct PendingCameraPose {
  bool valid = false;
  bool isPerspective = false;
  OrthoState ortho{};
  PerspState persp{};
  bool requestBestView = false;
  float bestViewScale = 0.9f;
};

struct RendererOffsets {
  size_t qtglViewerOffset = 0xA8;
  int qtglRefreshSlot = 35;

  size_t viewerModelOffset = 0x188;
  size_t viewerCameraOffset = 0x1E8;

  size_t orthoScaleOffset = 0x18;
  size_t orthoTranslateOffset = 0x30;
  size_t orthoTranslateMirror1 = 0x48;
  size_t orthoTranslateMirror2 = 0x60;
  size_t orthoRotateOffset = 0x78;
  size_t orthoRotateDragCopy = 0x98;
  size_t orthoLockedOffset = 0x388;

  size_t perspFovYOffset = 0x20;
  size_t perspNearZOffset = 0x28;
  size_t perspFarZOffset = 0x30;
  size_t perspTranslateOffset = 0x50;
  size_t perspRotateOffset = 0x98;
  size_t perspLockedOffset = 0x198;
};

class RendererBridge {
 public:
  static RendererBridge& Get();

  // Resolves SceneRenderer.dll / QtGlRenderer.dll symbols and installs hooks.
  // Waits up to waitMs for renderer DLLs to load if injected at startup.
  bool Initialize(const std::atomic<bool>& stopFlag, int waitMs = 30000);

  // Restores hooks and waits for any in-flight Frame() hook calls to finish.
  void Shutdown();

  // Thread-safe snapshot of the most recent live camera / viewport / model.
  CameraSnapshot GetSnapshot() const;

  // Submits a new pose to be applied on the render thread before the next
  // frame, and wakes QtGlRenderer::Refresh(viewer) immediately.
  bool SubmitPendingPose(const PendingCameraPose& pose);

  // Requests OrthographicCamera::BestView / PerspectiveCamera::ResetView on
  // the render thread.
  bool RequestBestView(float margin = 0.9f);

  // Wakes the active QtGlRenderer without changing camera state.
  bool RequestRefresh();

  // Wakes all QtGlRenderer instances once so an idle viewport captures state.
  void WakeRenderers();

  // Installs a lightweight 100ms Win32 timer on Bambu Scan's GUI thread so
  // multi-pane hover / active-window viewer selection runs safely on the Qt
  // main thread.
  void EnsureGuiTimer(HWND mainHwnd);

  // Internal hook handlers called from ViewerFrameHook / GuiTimerProc.
  void OnViewerFrame(void* viewer);
  void OnGuiTimer();

 private:
  RendererBridge() = default;

  bool ResolveSymbols();
  void ProbeOffsets();
  bool InstallHooks();
  void UninstallHooks();

  bool IsQtGlWidget(const void* widget) const;
  bool IsQtGlViewer(const void* viewer) const;
  bool IsOrthoCamera(const void* cam) const;
  bool IsPerspCamera(const void* cam) const;
  bool EnsureViewerVtableHooked(void* viewer);
  bool ReadLiveCamera(void* viewer, CameraSnapshot& out) const;
  void ApplyPendingToCamera(void* viewer, void* cam,
                            const PendingCameraPose& pending);

  HMODULE sceneDll_ = nullptr;
  HMODULE qtglDll_ = nullptr;
  HMODULE uiDll_ = nullptr;

  // Resolved RTTI / vtables
  void* qtglViewerVtable_ = nullptr;
  void* qtglQObjVtable_ = nullptr;
  void* orthoVtableObj_ = nullptr;
  void* orthoVtableEv_ = nullptr;
  void* perspVtableObj_ = nullptr;
  void* perspVtableEv_ = nullptr;

  // Resolved Qt6 helpers (for multi-pane visibility / hover / active window)
  void* fnQAppAllWidgets_ = nullptr;
  void* fnQAppActiveWindow_ = nullptr;
  void* fnQObjInherits_ = nullptr;
  void* fnQWidgetIsVisible_ = nullptr;
  void* fnQWidgetUnderMouse_ = nullptr;
  void* fnQWidgetWindow_ = nullptr;
  void* fnQWidgetParent_ = nullptr;
  void* fnQArrayDataDeallocate_ = nullptr;

  // Resolved functions
  void* fnViewerFrame_ = nullptr;
  void* fnViewerGetViewPort_ = nullptr;
  void* fnViewerGetFrameCount_ = nullptr;
  void* fnViewerGetCamera_ = nullptr;
  void* fnViewerGetSceneData_ = nullptr;
  void* fnModelGetBBox_ = nullptr;
  void* fnQtRefresh_ = nullptr;

  void* fnOrthoGetMatrix_ = nullptr;
  void* fnOrthoGetTranslate_ = nullptr;
  void* fnOrthoGetRotate_ = nullptr;
  void* fnOrthoSetTranslate_ = nullptr;
  void* fnOrthoSetRotate_ = nullptr;
  void* fnOrthoBestView_ = nullptr;

  void* fnPerspGetFovY_ = nullptr;
  void* fnPerspGetNearZ_ = nullptr;
  void* fnPerspGetFarZ_ = nullptr;
  void* fnPerspGetTranslate_ = nullptr;
  void* fnPerspGetRotate_ = nullptr;
  void* fnPerspSetMatrix_ = nullptr;
  void* fnPerspSetFovY_ = nullptr;
  void* fnPerspResetView_ = nullptr;

  RendererOffsets offsets_{};

  // Hook slots (primary + dynamically discovered QtGlRenderer subclass vtables)
  struct HookedSlot {
    void* vtable = nullptr;
    void** slot = nullptr;
    void* orig = nullptr;
  };
  mutable std::mutex hookMutex_;
  std::vector<HookedSlot> hookedVtables_;
  void** iatFrameSlot_ = nullptr;
  void* iatFrameOrig_ = nullptr;

  HWND guiTimerHwnd_ = nullptr;
  std::atomic<bool> guiTimerInstalled_{false};
  std::atomic<int> inGuiTimerCount_{0};

  std::atomic<void*> activeViewer_{nullptr};
  std::atomic<int> activeArea_{0};
  std::atomic<bool> activeHasModel_{false};
  std::atomic<int> inHookCount_{0};
  std::atomic<bool> hooksInstalled_{false};

  mutable std::mutex stateMutex_;
  CameraSnapshot snapshot_{};
  PendingCameraPose pending_{};
};

}  // namespace bambu6dof
