#include "navlib_controller.h"

#include "common/log.h"
#include "common/win_util.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>

namespace bambu6dof {

namespace {

constexpr double kPi = 3.14159265358979323846;

Mat4 ToMat4(const navlib::matrix_t& m) {
  Mat4 out{};
  for (size_t i = 0; i < 16; ++i) {
    out.m[i] = m[i];
  }
  return out;
}

navlib::matrix_t ToNavMatrix(const Mat4& m) {
  navlib::matrix_t out{};
  for (size_t i = 0; i < 16; ++i) {
    out[i] = m.m[i];
  }
  return out;
}

Vec3 QuatRotateVec(const Quat& q, const Vec3& v) {
  const Vec3 u{q.x, q.y, q.z};
  const double s = q.w;
  return u * (2.0 * Dot(u, v)) + v * (s * s - Dot(u, u)) +
         Cross(u, v) * (2.0 * s);
}

Quat AxisAngleQuat(Vec3 axis, double rad) {
  axis = Normalize(axis);
  const double half = rad * 0.5;
  const double s = std::sin(half);
  return {axis.x * s, axis.y * s, axis.z * s, std::cos(half)};
}

NavlibController* Self(navlib::param_t p) {
  return reinterpret_cast<NavlibController*>(static_cast<uintptr_t>(p));
}

// ---- C-ABI property trampolines for TDxNavLib.dll -------------------------

long __cdecl GetCoordSysCb(navlib::param_t p, navlib::property_t,
                           navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::matrix_type;
  return Self(p)->GetCoordinateSystem(v->matrix);
}

long __cdecl GetFrontViewCb(navlib::param_t p, navlib::property_t,
                            navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::matrix_type;
  return Self(p)->GetFrontView(v->matrix);
}

long __cdecl GetCamMatCb(navlib::param_t p, navlib::property_t,
                         navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::matrix_type;
  return Self(p)->GetCameraMatrix(v->matrix);
}

long __cdecl SetCamMatCb(navlib::param_t p, navlib::property_t,
                         const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetCameraMatrix(v->matrix);
}

long __cdecl GetCamTargetCb(navlib::param_t p, navlib::property_t,
                            navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::point_type;
  return Self(p)->GetCameraTarget(v->point);
}

long __cdecl SetCamTargetCb(navlib::param_t p, navlib::property_t,
                            const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetCameraTarget(v->point);
}

long __cdecl GetPtrPosCb(navlib::param_t p, navlib::property_t,
                         navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::point_type;
  return Self(p)->GetPointerPosition(v->point);
}

long __cdecl SetPtrPosCb(navlib::param_t p, navlib::property_t,
                         const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetPointerPosition(v->point);
}

long __cdecl GetConstPlaneCb(navlib::param_t p, navlib::property_t,
                             navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::plane_type;
  return Self(p)->GetViewConstructionPlane(v->plane);
}

long __cdecl GetViewExtCb(navlib::param_t p, navlib::property_t,
                          navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::box_type;
  return Self(p)->GetViewExtents(v->box);
}

long __cdecl SetViewExtCb(navlib::param_t p, navlib::property_t,
                          const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetViewExtents(v->box);
}

long __cdecl GetFocusDistCb(navlib::param_t p, navlib::property_t,
                            navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::double_type;
  return Self(p)->GetViewFocusDistance(v->d);
}

long __cdecl GetViewFovCb(navlib::param_t p, navlib::property_t,
                          navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::double_type;
  return Self(p)->GetViewFOV(v->d);
}

long __cdecl SetViewFovCb(navlib::param_t p, navlib::property_t,
                          const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetViewFOV(v->d);
}

long __cdecl GetViewFrustumCb(navlib::param_t p, navlib::property_t,
                              navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::frustum_type;
  return Self(p)->GetViewFrustum(v->frustum);
}

long __cdecl SetViewFrustumCb(navlib::param_t p, navlib::property_t,
                              const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetViewFrustum(v->frustum);
}

long __cdecl GetIsPerspCb(navlib::param_t p, navlib::property_t,
                          navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::bool_type;
  return Self(p)->GetIsViewPerspective(v->b);
}

long __cdecl GetIsRotCb(navlib::param_t p, navlib::property_t,
                        navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::bool_type;
  return Self(p)->GetIsViewRotatable(v->b);
}

long __cdecl GetModelExtCb(navlib::param_t p, navlib::property_t,
                           navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::box_type;
  return Self(p)->GetModelExtents(v->box);
}

long __cdecl GetSelExtCb(navlib::param_t p, navlib::property_t,
                         navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::box_type;
  return Self(p)->GetSelectionExtents(v->box);
}

long __cdecl GetSelMatCb(navlib::param_t p, navlib::property_t,
                         navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::matrix_type;
  return Self(p)->GetSelectionTransform(v->matrix);
}

long __cdecl SetSelMatCb(navlib::param_t p, navlib::property_t,
                         const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetSelectionTransform(v->matrix);
}

long __cdecl GetSelEmptyCb(navlib::param_t p, navlib::property_t,
                           navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::bool_type;
  return Self(p)->GetIsSelectionEmpty(v->b);
}

long __cdecl GetUnitsCb(navlib::param_t p, navlib::property_t,
                        navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::double_type;
  return Self(p)->GetUnitsToMeters(v->d);
}

long __cdecl GetFloorCb(navlib::param_t p, navlib::property_t,
                        navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::plane_type;
  return Self(p)->GetFloorPlane(v->plane);
}

long __cdecl GetHitLookAtCb(navlib::param_t p, navlib::property_t,
                            navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::point_type;
  return Self(p)->GetHitLookAt(v->point);
}

long __cdecl SetHitApertureCb(navlib::param_t p, navlib::property_t,
                              const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetHitAperture(v->d);
}

long __cdecl SetHitDirCb(navlib::param_t p, navlib::property_t,
                         const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetHitDirection(v->vector);
}

long __cdecl SetHitFromCb(navlib::param_t p, navlib::property_t,
                          const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetHitLookFrom(v->point);
}

long __cdecl SetHitSelOnlyCb(navlib::param_t p, navlib::property_t,
                             const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetHitSelectionOnly(v->b != 0);
}

long __cdecl GetPivotPosCb(navlib::param_t p, navlib::property_t,
                           navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::point_type;
  return Self(p)->GetPivotPosition(v->point);
}

long __cdecl SetPivotPosCb(navlib::param_t p, navlib::property_t,
                           const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetPivotPosition(v->point);
}

long __cdecl GetPivotUserCb(navlib::param_t p, navlib::property_t,
                            navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::bool_type;
  return Self(p)->IsUserPivot(v->b);
}

long __cdecl GetPivotVisCb(navlib::param_t p, navlib::property_t,
                           navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  v->type = navlib::bool_type;
  return Self(p)->GetPivotVisible(v->b);
}

long __cdecl SetPivotVisCb(navlib::param_t p, navlib::property_t,
                           const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetPivotVisible(v->b != 0);
}

long __cdecl SetTransactionCb(navlib::param_t p, navlib::property_t,
                              const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetTransaction(v->l);
}

long __cdecl SetMotionCb(navlib::param_t p, navlib::property_t,
                         const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetMotionFlag(v->b != 0);
}

long __cdecl SetActiveCmdCb(navlib::param_t p, navlib::property_t,
                            const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  std::string cmd;
  if (v->type == navlib::cstr_type && v->cstr_.p) {
    cmd.assign(v->cstr_.p);
  } else if (v->type == navlib::string_type && v->string.p) {
    cmd.assign(v->string.p);
  }
  return Self(p)->SetActiveCommand(std::move(cmd));
}

long __cdecl SetSettingsChangedCb(navlib::param_t p, navlib::property_t,
                                  const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetSettingsChanged(v->l);
}

long __cdecl SetKeyPressCb(navlib::param_t p, navlib::property_t,
                           const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetKeyPress(v->l);
}

long __cdecl SetKeyReleaseCb(navlib::param_t p, navlib::property_t,
                             const navlib::value_t* v) {
  if (!v) return navlib::make_result_code(navlib::navlib_errc::invalid_argument);
  return Self(p)->SetKeyRelease(v->l);
}

}  // namespace

NavlibController::~NavlibController() {
  Shutdown();
}

long NavlibController::Write(navlib::property_t prop,
                             const navlib::value_t& val) {
  if (handle_ == navlib::kInvalidHandle || !rt_.writeValue) {
    return navlib::make_result_code(navlib::navlib_errc::invalid_operation);
  }
  return rt_.writeValue(handle_, prop, &val);
}

bool NavlibController::Initialize(const BridgeConfig& cfg) {
  cfg_ = cfg;
  if (initialized_) {
    return true;
  }

  if (!rt_.Load()) {
    LOG_ERR(
        "Failed to load TDxNavLib.dll (is 3Dconnexion 3DxWare driver "
        "installed?)");
    return false;
  }

  const navlib::param_t cookie =
      static_cast<navlib::param_t>(reinterpret_cast<uintptr_t>(this));
  const navlib::accessor_t accessors[] = {
      {navlib::commands_activeCommand_k, nullptr, &SetActiveCmdCb, cookie},
      {navlib::events_keyPress_k, nullptr, &SetKeyPressCb, cookie},
      {navlib::events_keyRelease_k, nullptr, &SetKeyReleaseCb, cookie},
      {navlib::settings_changed_k, nullptr, &SetSettingsChangedCb, cookie},

      {navlib::coordinate_system_k, &GetCoordSysCb, nullptr, cookie},
      {navlib::views_front_k, &GetFrontViewCb, nullptr, cookie},

      {navlib::motion_k, nullptr, &SetMotionCb, cookie},
      {navlib::transaction_k, nullptr, &SetTransactionCb, cookie},

      {navlib::view_affine_k, &GetCamMatCb, &SetCamMatCb, cookie},
      {navlib::view_constructionPlane_k, &GetConstPlaneCb, nullptr, cookie},
      {navlib::view_extents_k, &GetViewExtCb, &SetViewExtCb, cookie},
      {navlib::view_focusDistance_k, &GetFocusDistCb, nullptr, cookie},
      {navlib::view_fov_k, &GetViewFovCb, &SetViewFovCb, cookie},
      {navlib::view_frustum_k, &GetViewFrustumCb, &SetViewFrustumCb, cookie},
      {navlib::view_perspective_k, &GetIsPerspCb, nullptr, cookie},
      {navlib::view_target_k, &GetCamTargetCb, &SetCamTargetCb, cookie},
      {navlib::view_rotatable_k, &GetIsRotCb, nullptr, cookie},
      {navlib::pointer_position_k, &GetPtrPosCb, &SetPtrPosCb, cookie},

      {navlib::pivot_position_k, &GetPivotPosCb, &SetPivotPosCb, cookie},
      {navlib::pivot_user_k, &GetPivotUserCb, nullptr, cookie},
      {navlib::pivot_visible_k, &GetPivotVisCb, &SetPivotVisCb, cookie},

      {navlib::hit_lookfrom_k, nullptr, &SetHitFromCb, cookie},
      {navlib::hit_direction_k, nullptr, &SetHitDirCb, cookie},
      {navlib::hit_aperture_k, nullptr, &SetHitApertureCb, cookie},
      {navlib::hit_lookat_k, &GetHitLookAtCb, nullptr, cookie},
      {navlib::hit_selectionOnly_k, nullptr, &SetHitSelOnlyCb, cookie},

      {navlib::model_extents_k, &GetModelExtCb, nullptr, cookie},
      {navlib::selection_empty_k, &GetSelEmptyCb, nullptr, cookie},
      {navlib::selection_extents_k, &GetSelExtCb, nullptr, cookie},
      {navlib::selection_affine_k, &GetSelMatCb, &SetSelMatCb, cookie},
      {navlib::model_unitsToMeters_k, &GetUnitsCb, nullptr, cookie},
      {navlib::model_floorPlane_k, &GetFloorCb, nullptr, cookie},
  };

  navlib::nlCreateOptions_t opts{};
  opts.size = sizeof(navlib::nlCreateOptions_t);
  opts.bMultiThreaded = true;
  opts.options = navlib::none;  // row-vector / row-major matrices

  const long rc = rt_.create(&handle_, cfg_.profileHint.c_str(), accessors,
                             std::size(accessors), &opts);
  if (rc != 0 || handle_ == navlib::kInvalidHandle) {
    LOG_ERR("NavLib NlCreate failed: rc=0x%lx", static_cast<unsigned long>(rc));
    handle_ = navlib::kInvalidHandle;
    rt_.Unload();
    return false;
  }

  initialized_ = true;
  LOG_INF("NavLib enabled via runtime TDxNavLib.dll (profile=\"%s\", allow_roll=%d)",
          cfg_.profileHint.c_str(), cfg_.allowRoll ? 1 : 0);

  if (!cfg_.allowRoll) {
    navlib::value_t v{};
    v.type = navlib::bool_type;
    v.b = 1;
    Write("settings.LockHorizon", v);
  }

  ExportDefaultCommands();

  const bool focused = IsProcessForeground(GetCurrentProcessId());
  SetForegroundFocus(focused);
  return true;
}

void NavlibController::ExportDefaultCommands() {
  static navlib::SiActionNodeEx_t fitNode{
      sizeof(navlib::SiActionNodeEx_t),
      navlib::SI_ACTION_NODE,
      nullptr,
      nullptr,
      "V3DCMD_VIEW_FIT",
      "Best View / Fit",
      "Fit model to view",
  };
  static navlib::SiActionNodeEx_t rootNode{
      sizeof(navlib::SiActionNodeEx_t),
      navlib::SI_ACTIONSET_NODE,
      nullptr,
      &fitNode,
      "Default",
      "Bambu Scan 6DOF",
      nullptr,
  };

  navlib::value_t treeVal{};
  treeVal.type = navlib::actionnodeexptr_type;
  treeVal.pnode = &rootNode;
  Write(navlib::commands_tree_k, treeVal);

  static char setId[] = "Default";
  navlib::value_t setVal{};
  setVal.type = navlib::cstr_type;
  setVal.cstr_ = {setId, sizeof(setId) - 1};
  if (Write(navlib::commands_activeSet_k, setVal) != 0) {
    setVal.type = navlib::string_type;
    setVal.string = {setId, sizeof(setId)};
    Write(navlib::commands_activeSet_k, setVal);
  }
}

void NavlibController::Shutdown() {
  if (!initialized_) {
    rt_.Unload();
    return;
  }
  SetForegroundFocus(false);
  if (handle_ != navlib::kInvalidHandle && rt_.close) {
    rt_.close(handle_);
    handle_ = navlib::kInvalidHandle;
  }
  rt_.Unload();
  initialized_ = false;
  LOG_INF("NavLib disabled");
}

void NavlibController::SetForegroundFocus(bool focused) {
  if (!initialized_) {
    return;
  }
  if (focused == lastFocused_) {
    return;
  }
  lastFocused_ = focused;

  navlib::value_t v{};
  v.type = navlib::bool_type;
  v.b = (focused && cfg_.enabled) ? 1 : 0;
  const long rcActive = Write(navlib::active_k, v);
  const long rcFocus = Write(navlib::focus_k, v);
  LOG_DBG("NavLib focus=%d active=%d (rc=%ld/%ld)", v.b ? 1 : 0,
          v.b ? 1 : 0, rcFocus, rcActive);
}

CameraSnapshot NavlibController::GetEffectiveSnapshot() const {
  CameraSnapshot snap = RendererBridge::Get().GetSnapshot();
  if (!snap.valid) {
    return snap;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (hasCommittedPose_) {
    const unsigned long long elapsed = GetTickCount64() - commitTickMs_;
    if (snap.seq <= commitBaseSeq_ && elapsed < 100) {
      snap.isPerspective = committedIsPersp_;
      if (committedIsPersp_) {
        snap.persp = committedPersp_;
      } else {
        snap.ortho = committedOrtho_;
      }
    }
  }
  return snap;
}

// ---- ISpace3D -------------------------------------------------------------

long NavlibController::GetCoordinateSystem(navlib::matrix_t& matrix) const {
  // Bambu Scan is Z-up right-handed. Map world -> NavLib (X-right, Y-up, Z-out):
  //   App +X -> NavLib +X
  //   App +Y -> NavLib -Z (into screen)
  //   App +Z -> NavLib +Y (up)
  const navlib::matrix_t cs = {{
      1.0,  0.0,  0.0, 0.0,
      0.0,  0.0, -1.0, 0.0,
      0.0,  1.0,  0.0, 0.0,
      0.0,  0.0,  0.0, 1.0,
  }};
  matrix = cs;
  return 0;
}

long NavlibController::GetFrontView(navlib::matrix_t& matrix) const {
  // Inverse of GetCoordinateSystem: camera looking along +Y with +Z up.
  const navlib::matrix_t front = {{
      1.0,  0.0, 0.0, 0.0,
      0.0,  0.0, 1.0, 0.0,
      0.0, -1.0, 0.0, 0.0,
      0.0,  0.0, 0.0, 1.0,
  }};
  matrix = front;
  return 0;
}

// ---- IView ----------------------------------------------------------------

long NavlibController::GetCameraMatrix(navlib::matrix_t& matrix) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  double depth = 500.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!motionActive_ && !inTransaction_ && snap.modelBBox.valid) {
      const_cast<NavlibController*>(this)->depthOffset_ =
          ComputeDepthOffset(snap.modelBBox);
    }
    depth = depthOffset_;
  }
  const NavCameraFrame frame =
      snap.isPerspective
          ? PerspToNavLib(snap.persp, snap.viewW, snap.viewH, snap.modelBBox)
          : OrthoToNavLib(snap.ortho, snap.viewW, snap.viewH, depth,
                          snap.modelBBox);
  matrix = ToNavMatrix(frame.cameraMatrix);
  return 0;
}

long NavlibController::GetCameraTarget(navlib::point_t& target) const {
  (void)target;
  // Free camera: returning a fixed target locks NavLib out of panning.
  return navlib::make_result_code(navlib::navlib_errc::no_data_available);
}

long NavlibController::GetPointerPosition(navlib::point_t& position) const {
  (void)position;
  return navlib::make_result_code(navlib::navlib_errc::no_data_available);
}

long NavlibController::GetViewConstructionPlane(navlib::plane_t& plane) const {
  (void)plane;
  return navlib::make_result_code(navlib::navlib_errc::no_data_available);
}

long NavlibController::GetViewExtents(navlib::box_t& extents) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  double depth = 500.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    depth = depthOffset_;
  }
  const NavCameraFrame frame =
      snap.isPerspective
          ? PerspToNavLib(snap.persp, snap.viewW, snap.viewH, snap.modelBBox)
          : OrthoToNavLib(snap.ortho, snap.viewW, snap.viewH, depth,
                          snap.modelBBox);
  extents.min = {frame.extents.minX, frame.extents.minY, frame.extents.minZ};
  extents.max = {frame.extents.maxX, frame.extents.maxY, frame.extents.maxZ};
  return 0;
}

long NavlibController::GetViewFocusDistance(double& distance) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  double depth = 500.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    depth = depthOffset_;
  }
  const NavCameraFrame frame =
      snap.isPerspective
          ? PerspToNavLib(snap.persp, snap.viewW, snap.viewH, snap.modelBBox)
          : OrthoToNavLib(snap.ortho, snap.viewW, snap.viewH, depth,
                          snap.modelBBox);
  distance = frame.focusDistance;
  return 0;
}

long NavlibController::GetViewFOV(double& fov) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  if (!snap.isPerspective) {
    fov = 45.0 * kPi / 180.0;
    return 0;
  }
  fov = std::clamp(snap.persp.fovYDeg, 1.0, 175.0) * kPi / 180.0;
  return 0;
}

long NavlibController::GetViewFrustum(navlib::frustum_t& frustum) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid || !snap.isPerspective) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  const NavCameraFrame frame =
      PerspToNavLib(snap.persp, snap.viewW, snap.viewH, snap.modelBBox);
  frustum.left = frame.extents.minX;
  frustum.right = frame.extents.maxX;
  frustum.bottom = frame.extents.minY;
  frustum.top = frame.extents.maxY;
  frustum.nearVal = snap.persp.nearZ > 1e-6 ? snap.persp.nearZ : 0.1;
  frustum.farVal = snap.persp.farZ > frustum.nearVal ? snap.persp.farZ : 10000.0;
  return 0;
}

long NavlibController::GetIsViewPerspective(navlib::bool_t& perspective) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  perspective = (snap.valid && snap.isPerspective) ? 1 : 0;
  return 0;
}

long NavlibController::GetIsViewRotatable(navlib::bool_t& isRotatable) const {
  isRotatable = 1;
  return 0;
}

long NavlibController::SetCameraMatrix(const navlib::matrix_t& matrix) {
  std::lock_guard<std::mutex> lock(mutex_);
  txMatrix_ = ToMat4(matrix);
  txHasMatrix_ = true;
  if (!inTransaction_) {
    CommitTransactionLocked();
  }
  return 0;
}

long NavlibController::SetCameraTarget(const navlib::point_t& target) {
  (void)target;
  return navlib::make_result_code(navlib::navlib_errc::function_not_supported);
}

long NavlibController::SetPointerPosition(const navlib::point_t& position) {
  (void)position;
  return navlib::make_result_code(navlib::navlib_errc::function_not_supported);
}

long NavlibController::SetViewExtents(const navlib::box_t& extents) {
  std::lock_guard<std::mutex> lock(mutex_);
  txExtents_.minX = extents.min.x;
  txExtents_.minY = extents.min.y;
  txExtents_.minZ = extents.min.z;
  txExtents_.maxX = extents.max.x;
  txExtents_.maxY = extents.max.y;
  txExtents_.maxZ = extents.max.z;
  txHasExtents_ = true;
  if (!inTransaction_) {
    CommitTransactionLocked();
  }
  return 0;
}

long NavlibController::SetViewFOV(double fov) {
  std::lock_guard<std::mutex> lock(mutex_);
  txFovRad_ = fov;
  txHasFov_ = true;
  if (!inTransaction_) {
    CommitTransactionLocked();
  }
  return 0;
}

long NavlibController::SetViewFrustum(const navlib::frustum_t& frustum) {
  (void)frustum;
  return navlib::make_result_code(navlib::navlib_errc::function_not_supported);
}

// ---- IModel ---------------------------------------------------------------

long NavlibController::GetModelExtents(navlib::box_t& extents) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid || !snap.modelBBox.valid) {
    extents = {{-50.0, -50.0, -50.0}, {50.0, 50.0, 50.0}};
    return 0;
  }
  extents.min = {snap.modelBBox.min.x, snap.modelBBox.min.y, snap.modelBBox.min.z};
  extents.max = {snap.modelBBox.max.x, snap.modelBBox.max.y, snap.modelBBox.max.z};
  return 0;
}

long NavlibController::GetSelectionExtents(navlib::box_t& extents) const {
  (void)extents;
  return navlib::make_result_code(navlib::navlib_errc::no_data_available);
}

long NavlibController::GetSelectionTransform(navlib::matrix_t& transform) const {
  (void)transform;
  return navlib::make_result_code(navlib::navlib_errc::function_not_supported);
}

long NavlibController::GetIsSelectionEmpty(navlib::bool_t& empty) const {
  empty = 1;
  return 0;
}

long NavlibController::SetSelectionTransform(const navlib::matrix_t& matrix) {
  (void)matrix;
  return navlib::make_result_code(navlib::navlib_errc::invalid_operation);
}

long NavlibController::GetUnitsToMeters(double& meters) const {
  // Bambu Scan scene units are millimeters.
  meters = 0.001;
  return 0;
}

long NavlibController::GetFloorPlane(navlib::plane_t& floor) const {
  // Z-up ground plane at Z = 0.
  floor = {{0.0, 0.0, 1.0}, 0.0};
  return 0;
}

// ---- IHit -----------------------------------------------------------------

long NavlibController::GetHitLookAt(navlib::point_t& position) const {
  const CameraSnapshot snap = GetEffectiveSnapshot();
  if (!snap.valid || !snap.modelBBox.valid) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  Vec3 origin{};
  Vec3 dir{};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    origin = hitOrigin_;
    dir = hitDir_;
  }
  Vec3 hit{};
  if (!RayIntersectAABB(origin, dir, snap.modelBBox, hit)) {
    return navlib::make_result_code(navlib::navlib_errc::no_data_available);
  }
  position = {hit.x, hit.y, hit.z};
  return 0;
}

long NavlibController::SetHitAperture(double aperture) {
  std::lock_guard<std::mutex> lock(mutex_);
  hitAperture_ = aperture;
  return 0;
}

long NavlibController::SetHitDirection(const navlib::vector_t& direction) {
  std::lock_guard<std::mutex> lock(mutex_);
  hitDir_ = {direction.x, direction.y, direction.z};
  return 0;
}

long NavlibController::SetHitLookFrom(const navlib::point_t& eye) {
  std::lock_guard<std::mutex> lock(mutex_);
  hitOrigin_ = {eye.x, eye.y, eye.z};
  return 0;
}

long NavlibController::SetHitSelectionOnly(bool onlySelection) {
  std::lock_guard<std::mutex> lock(mutex_);
  hitSelectionOnly_ = onlySelection;
  return 0;
}

// ---- IPivot ---------------------------------------------------------------

long NavlibController::GetPivotPosition(navlib::point_t& position) const {
  std::lock_guard<std::mutex> lock(mutex_);
  position = {pivot_.x, pivot_.y, pivot_.z};
  return 0;
}

long NavlibController::IsUserPivot(navlib::bool_t& userPivot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  userPivot = userPivot_ ? 1 : 0;
  return 0;
}

long NavlibController::SetPivotPosition(const navlib::point_t& position) {
  std::lock_guard<std::mutex> lock(mutex_);
  pivot_ = {position.x, position.y, position.z};
  return 0;
}

long NavlibController::GetPivotVisible(navlib::bool_t& visible) const {
  std::lock_guard<std::mutex> lock(mutex_);
  visible = pivotVisible_ ? 1 : 0;
  return 0;
}

long NavlibController::SetPivotVisible(bool visible) {
  std::lock_guard<std::mutex> lock(mutex_);
  pivotVisible_ = visible;
  return 0;
}

// ---- IState ---------------------------------------------------------------

long NavlibController::SetTransaction(long transaction) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (transaction > 0) {
    inTransaction_ = true;
    txHasMatrix_ = false;
    txHasExtents_ = false;
    txHasFov_ = false;
  } else {
    inTransaction_ = false;
    CommitTransactionLocked();
  }
  return 0;
}

long NavlibController::SetMotionFlag(bool motion) {
  std::lock_guard<std::mutex> lock(mutex_);
  motionActive_ = motion;
  if (!motion) {
    hasCommittedPose_ = false;
  }
  LOG_DBG("NavLib motion=%d", motion ? 1 : 0);
  return 0;
}

void NavlibController::CommitTransactionLocked() {
  if (!txHasMatrix_ && !txHasExtents_ && !txHasFov_) {
    return;
  }

  CameraSnapshot snap = RendererBridge::Get().GetSnapshot();
  if (!snap.valid || snap.locked) {
    txHasMatrix_ = false;
    txHasExtents_ = false;
    txHasFov_ = false;
    return;
  }

  if (hasCommittedPose_ && snap.seq <= commitBaseSeq_ &&
      (GetTickCount64() - commitTickMs_) < 100) {
    snap.isPerspective = committedIsPersp_;
    if (committedIsPersp_) {
      snap.persp = committedPersp_;
    } else {
      snap.ortho = committedOrtho_;
    }
  }

  PendingCameraPose pose{};
  pose.valid = true;
  pose.isPerspective = snap.isPerspective;

  if (!snap.isPerspective) {
    const Mat4 mat =
        txHasMatrix_
            ? txMatrix_
            : OrthoToNavLib(snap.ortho, snap.viewW, snap.viewH, depthOffset_,
                            snap.modelBBox)
                  .cameraMatrix;
    const NavExtents* extPtr = txHasExtents_ ? &txExtents_ : nullptr;
    pose.ortho = NavLibToOrtho(mat, extPtr, snap.viewW, snap.viewH,
                               depthOffset_, snap.ortho);

    committedIsPersp_ = false;
    committedOrtho_ = pose.ortho;
  } else {
    const Mat4 mat =
        txHasMatrix_
            ? txMatrix_
            : PerspToNavLib(snap.persp, snap.viewW, snap.viewH, snap.modelBBox)
                  .cameraMatrix;
    const double* fovPtr = txHasFov_ ? &txFovRad_ : nullptr;
    pose.persp = NavLibToPersp(mat, fovPtr, snap.persp);
    committedIsPersp_ = true;
    committedPersp_ = pose.persp;
  }

  hasCommittedPose_ = true;
  commitBaseSeq_ = snap.seq;
  commitTickMs_ = GetTickCount64();

  txHasMatrix_ = false;
  txHasExtents_ = false;
  txHasFov_ = false;

  const uint64_t n = txCount_.fetch_add(1, std::memory_order_relaxed) + 1;
  if (n <= 5 || (n % 200) == 0) {
    if (!pose.isPerspective) {
      LOG_DBG(
          "commit #%llu ortho scale=%.4f t=(%.2f, %.2f, %.2f) q=(%.4f, %.4f, "
          "%.4f, %.4f)",
          static_cast<unsigned long long>(n), pose.ortho.scale,
          pose.ortho.translate.x, pose.ortho.translate.y,
          pose.ortho.translate.z, pose.ortho.rotate.x, pose.ortho.rotate.y,
          pose.ortho.rotate.z, pose.ortho.rotate.w);
    } else {
      LOG_DBG("commit #%llu persp fov=%.2f t=(%.2f, %.2f, %.2f)",
              static_cast<unsigned long long>(n), pose.persp.fovYDeg,
              pose.persp.translate.x, pose.persp.translate.y,
              pose.persp.translate.z);
    }
  }

  RendererBridge::Get().SubmitPendingPose(pose);
}

// ---- IEvents --------------------------------------------------------------

long NavlibController::SetActiveCommand(std::string commandId) {
  LOG_INF("NavLib command: \"%s\"", commandId.c_str());
  if (commandId == "V3DCMD_VIEW_FIT" ||
      commandId == std::to_string(navlib::kV3dCmdViewFit)) {
    RendererBridge::Get().RequestBestView(0.9f);
    return 0;
  }
  return 0;
}

long NavlibController::SetSettingsChanged(long count) {
  LOG_DBG("NavLib settings changed rev=%ld", count);
  return 0;
}

long NavlibController::SetKeyPress(long vkey) {
  (void)vkey;
  return navlib::make_result_code(navlib::navlib_errc::function_not_supported);
}

long NavlibController::SetKeyRelease(long vkey) {
  (void)vkey;
  return navlib::make_result_code(navlib::navlib_errc::function_not_supported);
}

// ---- Live Simultaneous 6DOF Self-Test -------------------------------------

bool NavlibController::RunSimultaneous6DofSelfTest() {
  LOG_INF("SELFTEST: starting simultaneous 6DOF verification");
  RendererBridge::Get().WakeRenderers();

  CameraSnapshot start{};
  for (int i = 0; i < 50; ++i) {
    start = RendererBridge::Get().GetSnapshot();
    if (start.valid) {
      break;
    }
    Sleep(100);
  }
  if (!start.valid) {
    LOG_ERR("SELFTEST: failed - no active camera snapshot");
    return false;
  }
  if (start.isPerspective) {
    LOG_WRN("SELFTEST: perspective mode active; running 6DOF test in persp");
  }

  LOG_INF(
      "SELFTEST initial: frames=%d vp=%dx%d scale=%.6f "
      "t=(%.3f, %.3f, %.3f) q=(%.5f, %.5f, %.5f, %.5f) bboxValid=%d",
      start.frameCount, start.viewW, start.viewH, start.ortho.scale,
      start.ortho.translate.x, start.ortho.translate.y, start.ortho.translate.z,
      start.ortho.rotate.x, start.ortho.rotate.y, start.ortho.rotate.z,
      start.ortho.rotate.w, start.modelBBox.valid ? 1 : 0);

  navlib::matrix_t initMat{};
  navlib::box_t initExt{};
  if (GetCameraMatrix(initMat) != 0 || GetViewExtents(initExt) != 0) {
    LOG_ERR("SELFTEST: GetCameraMatrix/GetViewExtents failed");
    return false;
  }

  const Vec3 ex0{initMat[0], initMat[1], initMat[2]};
  const Vec3 ey0{initMat[4], initMat[5], initMat[6]};
  const Vec3 ez0{initMat[8], initMat[9], initMat[10]};
  const Vec3 pos0{initMat[12], initMat[13], initMat[14]};
  const Vec3 pivot = start.modelBBox.valid
                         ? (start.modelBBox.min + start.modelBBox.max) * 0.5
                         : Vec3{0.0, 0.0, 0.0};

  CameraSnapshot peak{};
  bool peakCaptured = false;

  SetMotionFlag(true);
  constexpr int kFrames = 90;
  for (int i = 1; i <= kFrames; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(kFrames);
    const double s = std::sin(kPi * t);

    const double yaw = (20.0 * kPi / 180.0) * s;
    const double pitch = (-12.0 * kPi / 180.0) * s;
    const double roll = (18.0 * kPi / 180.0) * s;

    Quat dq = AxisAngleQuat(ey0, yaw);
    dq = QuatMultiply(dq, AxisAngleQuat(ex0, pitch));
    dq = QuatMultiply(dq, AxisAngleQuat(ez0, roll));

    const Vec3 ex1 = Normalize(QuatRotateVec(dq, ex0));
    const Vec3 ey1 = Normalize(QuatRotateVec(dq, ey0));
    const Vec3 ez1 = Normalize(Cross(ex1, ey1));
    const Vec3 pan = ex1 * (30.0 * s) + ey1 * (-20.0 * s);
    const Vec3 pos1 = pivot + QuatRotateVec(dq, pos0 - pivot) + pan;

    navlib::matrix_t m{};
    m[0] = ex1.x; m[1] = ex1.y; m[2] = ex1.z; m[3] = 0.0;
    m[4] = ey1.x; m[5] = ey1.y; m[6] = ey1.z; m[7] = 0.0;
    m[8] = ez1.x; m[9] = ez1.y; m[10] = ez1.z; m[11] = 0.0;
    m[12] = pos1.x; m[13] = pos1.y; m[14] = pos1.z; m[15] = 1.0;

    const double zoom = 1.0 + 0.30 * s;
    navlib::box_t ext = initExt;
    ext.min.x /= zoom;
    ext.max.x /= zoom;
    ext.min.y /= zoom;
    ext.max.y /= zoom;

    SetTransaction(i);
    SetCameraMatrix(m);
    SetViewExtents(ext);
    SetTransaction(0);

    Sleep(18);
    if (i == kFrames / 2) {
      Sleep(40);
      peak = RendererBridge::Get().GetSnapshot();
      peakCaptured = true;
    }
  }

  // Restore exact initial baseline
  SetTransaction(kFrames + 1);
  SetCameraMatrix(initMat);
  SetViewExtents(initExt);
  SetTransaction(0);
  SetMotionFlag(false);
  Sleep(100);

  const CameraSnapshot end = RendererBridge::Get().GetSnapshot();
  const int renderedFrames = end.frameCount - start.frameCount;

  LOG_INF(
      "SELFTEST peak: captured=%d frames=%d scale=%.6f t=(%.3f, %.3f, %.3f) "
      "q=(%.5f, %.5f, %.5f, %.5f)",
      peakCaptured ? 1 : 0, peak.frameCount, peak.ortho.scale,
      peak.ortho.translate.x, peak.ortho.translate.y, peak.ortho.translate.z,
      peak.ortho.rotate.x, peak.ortho.rotate.y, peak.ortho.rotate.z,
      peak.ortho.rotate.w);
  LOG_INF(
      "SELFTEST end: frames=%d deltaFrames=%d scale=%.6f t=(%.3f, %.3f, %.3f) "
      "q=(%.5f, %.5f, %.5f, %.5f)",
      end.frameCount, renderedFrames, end.ortho.scale, end.ortho.translate.x,
      end.ortho.translate.y, end.ortho.translate.z, end.ortho.rotate.x,
      end.ortho.rotate.y, end.ortho.rotate.z, end.ortho.rotate.w);

  const bool movedScale =
      std::fabs(peak.ortho.scale - start.ortho.scale) > 0.05 * start.ortho.scale;
  const bool movedTrans =
      Length(peak.ortho.translate - start.ortho.translate) > 5.0;
  const double qDot = std::fabs(
      peak.ortho.rotate.x * start.ortho.rotate.x +
      peak.ortho.rotate.y * start.ortho.rotate.y +
      peak.ortho.rotate.z * start.ortho.rotate.z +
      peak.ortho.rotate.w * start.ortho.rotate.w);
  const bool movedRot = qDot < 0.99;
  const bool restored =
      std::fabs(end.ortho.scale - start.ortho.scale) < 1e-3 &&
      Length(end.ortho.translate - start.ortho.translate) < 0.1;

  const bool pass =
      (renderedFrames > 0) && movedScale && movedTrans && movedRot && restored;
  LOG_INF("SELFTEST result=%s (frames=%d scale=%d trans=%d rot=%d restored=%d)",
          pass ? "PASS" : "FAIL", renderedFrames, movedScale ? 1 : 0,
          movedTrans ? 1 : 0, movedRot ? 1 : 0, restored ? 1 : 0);
  return pass;
}

}  // namespace bambu6dof
