#pragma once

#include "camera_math.h"

#include <windows.h>

#include <atomic>
#include <cstdint>
#include <mutex>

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

  // Internal hook handler called from ViewerFrameHook.
  void OnViewerFrame(void* viewer);

 private:
  RendererBridge() = default;

  bool ResolveSymbols();
  bool InstallHooks();
  void UninstallHooks();

  bool IsQtGlViewer(const void* viewer) const;
  bool IsOrthoCamera(const void* cam) const;
  bool IsPerspCamera(const void* cam) const;
  bool ReadLiveCamera(void* viewer, CameraSnapshot& out) const;
  void ApplyPendingToCamera(void* viewer, void* cam,
                            const PendingCameraPose& pending);

  HMODULE sceneDll_ = nullptr;
  HMODULE qtglDll_ = nullptr;
  HMODULE uiDll_ = nullptr;

  // Resolved RTTI / vtables
  void* qtglViewerVtable_ = nullptr;
  void* orthoVtableObj_ = nullptr;
  void* orthoVtableEv_ = nullptr;
  void* perspVtableObj_ = nullptr;
  void* perspVtableEv_ = nullptr;

  // Resolved functions
  void* fnViewerFrame_ = nullptr;
  void* fnViewerGetViewPort_ = nullptr;
  void* fnViewerGetFrameCount_ = nullptr;
  void* fnModelGetBBox_ = nullptr;
  void* fnQtRefresh_ = nullptr;

  void* fnOrthoSetTranslate_ = nullptr;
  void* fnOrthoSetRotate_ = nullptr;
  void* fnOrthoBestView_ = nullptr;

  void* fnPerspSetMatrix_ = nullptr;
  void* fnPerspSetFovY_ = nullptr;
  void* fnPerspResetView_ = nullptr;

  // Hook slots
  void** vtableFrameSlot_ = nullptr;
  void* vtableFrameOrig_ = nullptr;
  void** iatFrameSlot_ = nullptr;
  void* iatFrameOrig_ = nullptr;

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
