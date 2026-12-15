#pragma once

#include "camera_math.h"
#include "navlib_abi.h"
#include "renderer_bridge.h"

#include <atomic>
#include <mutex>
#include <string>

namespace bambu6dof {

struct BridgeConfig {
  std::string logLevel = "info";
  bool enabled = true;
  bool allowRoll = true;
  bool selfTestOnStart = false;
  std::string profileHint = "Bambu Scan";
};

class NavlibController final {
 public:
  NavlibController() = default;
  ~NavlibController();

  bool Initialize(const BridgeConfig& cfg);
  void Shutdown();

  // Updates NavLib active/focus properties when foreground state changes.
  void SetForegroundFocus(bool focused);

  // Runs a live simultaneous 6DOF self-test through the exact SetTransaction +
  // SetCameraMatrix + SetViewExtents commit path, verifying frame renders and
  // simultaneous changes across all 6 DOFs. Returns true on pass.
  bool RunSimultaneous6DofSelfTest();

  // NavLib property callbacks (invoked via C-ABI trampolines)
  long GetCoordinateSystem(navlib::matrix_t& matrix) const;
  long GetFrontView(navlib::matrix_t& matrix) const;

  long GetCameraMatrix(navlib::matrix_t& matrix) const;
  long GetCameraTarget(navlib::point_t& target) const;
  long GetPointerPosition(navlib::point_t& position) const;
  long GetViewConstructionPlane(navlib::plane_t& plane) const;
  long GetViewExtents(navlib::box_t& extents) const;
  long GetViewFocusDistance(double& distance) const;
  long GetViewFOV(double& fov) const;
  long GetViewFrustum(navlib::frustum_t& frustum) const;
  long GetIsViewPerspective(navlib::bool_t& perspective) const;
  long GetIsViewRotatable(navlib::bool_t& isRotatable) const;
  long SetCameraMatrix(const navlib::matrix_t& matrix);
  long SetCameraTarget(const navlib::point_t& target);
  long SetPointerPosition(const navlib::point_t& position);
  long SetViewExtents(const navlib::box_t& extents);
  long SetViewFOV(double fov);
  long SetViewFrustum(const navlib::frustum_t& frustum);

  long GetModelExtents(navlib::box_t& extents) const;
  long GetSelectionExtents(navlib::box_t& extents) const;
  long GetSelectionTransform(navlib::matrix_t& transform) const;
  long GetIsSelectionEmpty(navlib::bool_t& empty) const;
  long SetSelectionTransform(const navlib::matrix_t& matrix);
  long GetUnitsToMeters(double& meters) const;
  long GetFloorPlane(navlib::plane_t& floor) const;

  long GetHitLookAt(navlib::point_t& position) const;
  long SetHitAperture(double aperture);
  long SetHitDirection(const navlib::vector_t& direction);
  long SetHitLookFrom(const navlib::point_t& eye);
  long SetHitSelectionOnly(bool onlySelection);

  long GetPivotPosition(navlib::point_t& position) const;
  long IsUserPivot(navlib::bool_t& userPivot) const;
  long SetPivotPosition(const navlib::point_t& position);
  long GetPivotVisible(navlib::bool_t& visible) const;
  long SetPivotVisible(bool visible);

  long SetTransaction(long transaction);
  long SetMotionFlag(bool motion);

  long SetActiveCommand(std::string commandId);
  long SetSettingsChanged(long count);
  long SetKeyPress(long vkey);
  long SetKeyRelease(long vkey);

 private:
  long Write(navlib::property_t prop, const navlib::value_t& val);
  CameraSnapshot GetEffectiveSnapshot() const;
  void CommitTransactionLocked();
  void ExportDefaultCommands();

  BridgeConfig cfg_{};
  navlib::Runtime rt_{};
  navlib::nlHandle_t handle_ = navlib::kInvalidHandle;
  bool initialized_ = false;
  bool lastFocused_ = false;

  mutable std::mutex mutex_;
  double depthOffset_ = 500.0;
  bool motionActive_ = false;

  // Pending-commit tracking so multi-threaded NavLib queries immediately see
  // the last committed frame while RenderScene catches up.
  bool hasCommittedPose_ = false;
  uint64_t commitBaseSeq_ = 0;
  unsigned long long commitTickMs_ = 0;
  bool committedIsPersp_ = false;
  OrthoState committedOrtho_{};
  PerspState committedPersp_{};

  // Transaction scratchpad (written by SetCameraMatrix / SetViewExtents / SetViewFOV)
  bool inTransaction_ = false;
  bool txHasMatrix_ = false;
  Mat4 txMatrix_{};
  bool txHasExtents_ = false;
  NavExtents txExtents_{};
  bool txHasFov_ = false;
  double txFovRad_ = 0.0;

  // Hit-testing state
  Vec3 hitOrigin_{};
  Vec3 hitDir_{0.0, 0.0, -1.0};
  double hitAperture_ = 1.0;
  bool hitSelectionOnly_ = false;

  // Pivot state
  Vec3 pivot_{};
  bool userPivot_ = false;
  bool pivotVisible_ = false;

  std::atomic<uint64_t> txCount_{0};
};

}  // namespace bambu6dof
