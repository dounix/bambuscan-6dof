#pragma once

#include "camera_math.h"
#include "renderer_bridge.h"

#include <SpaceMouse/CNavigation3D.hpp>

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

class NavlibController final
    : public TDx::SpaceMouse::Navigation3D::CNavigation3D {
  using Base = TDx::SpaceMouse::Navigation3D::CNavigation3D;

 public:
  NavlibController();
  ~NavlibController() override;

  bool Initialize(const BridgeConfig& cfg);
  void Shutdown();

  // Updates NavLib active/focus properties when foreground state changes.
  void SetForegroundFocus(bool focused);

  // Runs a live simultaneous 6DOF self-test through the exact SetTransaction +
  // SetCameraMatrix + SetViewExtents commit path, verifying frame renders and
  // simultaneous changes across all 6 DOFs. Returns true on pass.
  bool RunSimultaneous6DofSelfTest();

 protected:
  // ISpace3D
  long GetCoordinateSystem(navlib::matrix_t& matrix) const override;
  long GetFrontView(navlib::matrix_t& matrix) const override;

  // IView
  long GetCameraMatrix(navlib::matrix_t& matrix) const override;
  long GetCameraTarget(navlib::point_t& target) const override;
  long GetPointerPosition(navlib::point_t& position) const override;
  long GetViewConstructionPlane(navlib::plane_t& plane) const override;
  long GetViewExtents(navlib::box_t& extents) const override;
  long GetViewFocusDistance(double& distance) const override;
  long GetViewFOV(double& fov) const override;
  long GetViewFrustum(navlib::frustum_t& frustum) const override;
  long GetIsViewPerspective(navlib::bool_t& perspective) const override;
  long GetIsViewRotatable(navlib::bool_t& isRotatable) const override;
  long SetCameraMatrix(const navlib::matrix_t& matrix) override;
  long SetCameraTarget(const navlib::point_t& target) override;
  long SetPointerPosition(const navlib::point_t& position) override;
  long SetViewExtents(const navlib::box_t& extents) override;
  long SetViewFOV(double fov) override;
  long SetViewFrustum(const navlib::frustum_t& frustum) override;

  // IModel
  long GetModelExtents(navlib::box_t& extents) const override;
  long GetSelectionExtents(navlib::box_t& extents) const override;
  long GetSelectionTransform(navlib::matrix_t& transform) const override;
  long GetIsSelectionEmpty(navlib::bool_t& empty) const override;
  long SetSelectionTransform(const navlib::matrix_t& matrix) override;
  long GetUnitsToMeters(double& meters) const override;
  long GetFloorPlane(navlib::plane_t& floor) const override;

  // IHit
  long GetHitLookAt(navlib::point_t& position) const override;
  long SetHitAperture(double aperture) override;
  long SetHitDirection(const navlib::vector_t& direction) override;
  long SetHitLookFrom(const navlib::point_t& eye) override;
  long SetHitSelectionOnly(bool onlySelection) override;

  // IPivot
  long GetPivotPosition(navlib::point_t& position) const override;
  long IsUserPivot(navlib::bool_t& userPivot) const override;
  long SetPivotPosition(const navlib::point_t& position) override;
  long GetPivotVisible(navlib::bool_t& visible) const override;
  long SetPivotVisible(bool visible) override;

  // IState
  long SetTransaction(long transaction) override;
  long SetMotionFlag(bool motion) override;

  // IEvents
  long SetActiveCommand(std::string commandId) override;
  long SetSettingsChanged(long count) override;
  long SetKeyPress(long vkey) override;
  long SetKeyRelease(long vkey) override;

 private:
  CameraSnapshot GetEffectiveSnapshot() const;
  void CommitTransactionLocked();
  void ExportDefaultCommands();

  BridgeConfig cfg_{};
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
