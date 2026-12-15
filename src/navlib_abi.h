#pragma once

#include <windows.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>

namespace navlib {

constexpr uint64_t kInvalidHandle = 0;
constexpr unsigned long kFacilityNavlib = 4;
constexpr int kV3dCmdViewFit = 2;

enum propertyType_t : int {
  auto_type = -2,
  unknown_type = -1,
  voidptr_type = 0,
  bool_type,
  long_type,
  float_type,
  double_type,
  point_type,
  vector_type,
  matrix_type,
  string_type,
  actionnodeexptr_type,
  plane_type,
  box_type,
  frustum_type,
  cstr_type,
  imagearray_type,
};

using property_t = const char*;
using bool_t = uint32_t;
using param_t = uint64_t;
using nlHandle_t = uint64_t;

struct point_t {
  double x;
  double y;
  double z;
};

struct vector_t {
  double x;
  double y;
  double z;
};

struct plane_t {
  vector_t n;
  double d;
};

struct box_t {
  point_t min;
  point_t max;
};

struct frustum_t {
  double left;
  double right;
  double bottom;
  double top;
  double nearVal;
  double farVal;
};

struct matrix_t {
  double m[16];
  double& operator[](size_t i) { return m[i]; }
  double operator[](size_t i) const { return m[i]; }
};

struct string_t {
  char* p;
  size_t length;
};

struct cstr_t {
  const char* p;
  size_t length;
};

struct imagearray_t {
  const void* p;
  size_t count;
};

enum SiActionNodeType_t : int {
  SI_ACTIONSET_NODE = 0,
  SI_CATEGORY_NODE = 1,
  SI_ACTION_NODE = 2,
};

struct SiActionNodeEx_t {
  uint32_t size;
  SiActionNodeType_t type;
  SiActionNodeEx_t* next;
  SiActionNodeEx_t* children;
  const char* id;
  const char* label;
  const char* description;
};

struct value_t {
  propertyType_t type;
  union {
    void* p;
    bool_t b;
    long l;
    float f;
    double d;
    point_t point;
    vector_t vector;
    plane_t plane;
    box_t box;
    frustum_t frustum;
    matrix_t matrix;
    const SiActionNodeEx_t* pnode;
    string_t string;
    cstr_t cstr_;
    imagearray_t imagearray;
  };
};

using fnGetProperty_t = long(__cdecl*)(param_t param, property_t name,
                                       value_t* value);
using fnSetProperty_t = long(__cdecl*)(param_t param, property_t name,
                                       const value_t* value);

struct accessor_t {
  property_t name;
  fnGetProperty_t fnGet;
  fnSetProperty_t fnSet;
  param_t param;
};

enum nlOptions_t : int {
  none = 0,
  nonqueued_messages = 1,
  column_vectors = 2,
  row_major_order = 2,
  no_ui = 4,
};

struct nlCreateOptions_t {
  uint32_t size;
  bool bMultiThreaded;
  nlOptions_t options;
};

static_assert(sizeof(nlCreateOptions_t) == 12,
              "nlCreateOptions_t ABI size mismatch");
static_assert(sizeof(accessor_t) == 32, "accessor_t ABI size mismatch");
static_assert(sizeof(SiActionNodeEx_t) == 48,
              "SiActionNodeEx_t ABI size mismatch");
static_assert(offsetof(value_t, matrix) == 8, "value_t ABI alignment mismatch");
static_assert(sizeof(value_t) == 136, "value_t ABI size mismatch");

inline long make_result_code(unsigned long x) {
  return static_cast<long>(x) <= 0
             ? static_cast<long>(x)
             : static_cast<long>((x & 0x0000FFFFUL) |
                                 (kFacilityNavlib << 16) | 0x80000000UL);
}

namespace navlib_errc {
enum navlib_errc_t : unsigned long {
  error = EIO,
  already_connected = EISCONN,
  function_not_supported = ENOSYS,
  invalid_argument = EINVAL,
  no_data_available = ENODATA,
  not_enough_memory = ENOMEM,
  insufficient_buffer = ENOBUFS,
  invalid_operation = EPERM,
  permission_denied = EACCES,
  property_not_found = 0x201,
  invalid_function = 0x202,
};
}  // namespace navlib_errc

// Property names expected by TDxNavLib.dll
constexpr property_t active_k = "active";
constexpr property_t focus_k = "focus";
constexpr property_t motion_k = "motion";
constexpr property_t coordinate_system_k = "coordinateSystem";
constexpr property_t transaction_k = "transaction";
constexpr property_t commands_tree_k = "commands.tree";
constexpr property_t commands_activeCommand_k = "commands.activeCommand";
constexpr property_t commands_activeSet_k = "commands.activeSet";
constexpr property_t view_affine_k = "view.affine";
constexpr property_t view_constructionPlane_k = "view.constructionPlane";
constexpr property_t view_extents_k = "view.extents";
constexpr property_t view_fov_k = "view.fov";
constexpr property_t view_frustum_k = "view.frustum";
constexpr property_t view_perspective_k = "view.perspective";
constexpr property_t view_target_k = "view.target";
constexpr property_t view_rotatable_k = "view.rotatable";
constexpr property_t view_focusDistance_k = "view.focusDistance";
constexpr property_t views_front_k = "views.front";
constexpr property_t pivot_position_k = "pivot.position";
constexpr property_t pivot_user_k = "pivot.user";
constexpr property_t pivot_visible_k = "pivot.visible";
constexpr property_t hit_lookfrom_k = "hit.lookfrom";
constexpr property_t hit_direction_k = "hit.direction";
constexpr property_t hit_aperture_k = "hit.aperture";
constexpr property_t hit_lookat_k = "hit.lookat";
constexpr property_t hit_selectionOnly_k = "hit.selectionOnly";
constexpr property_t selection_affine_k = "selection.affine";
constexpr property_t selection_empty_k = "selection.empty";
constexpr property_t selection_extents_k = "selection.extents";
constexpr property_t model_extents_k = "model.extents";
constexpr property_t model_floorPlane_k = "model.floorPlane";
constexpr property_t model_unitsToMeters_k = "model.unitsToMeters";
constexpr property_t pointer_position_k = "pointer.position";
constexpr property_t events_keyPress_k = "events.keyPress";
constexpr property_t events_keyRelease_k = "events.keyRelease";
constexpr property_t settings_changed_k = "settings.changed";

using NlCreateFn = long(__cdecl*)(nlHandle_t* pnh, const char* appname,
                                  const accessor_t property_accessors[],
                                  size_t accessor_count,
                                  const nlCreateOptions_t* options);
using NlCloseFn = long(__cdecl*)(nlHandle_t nh);
using NlReadValueFn = long(__cdecl*)(nlHandle_t nh, property_t name,
                                     value_t* value);
using NlWriteValueFn = long(__cdecl*)(nlHandle_t nh, property_t name,
                                      const value_t* value);
using NlGetTypeFn = propertyType_t(__cdecl*)(property_t name);

struct Runtime {
  HMODULE dll = nullptr;
  NlCreateFn create = nullptr;
  NlCloseFn close = nullptr;
  NlReadValueFn readValue = nullptr;
  NlWriteValueFn writeValue = nullptr;
  NlGetTypeFn getType = nullptr;

  bool Load() {
    if (dll && create && close && readValue && writeValue) {
      return true;
    }
    dll = LoadLibraryW(L"TDxNavLib.dll");
    if (!dll) {
      dll = LoadLibraryW(
          L"C:\\Program Files\\3Dconnexion\\3DxWare\\3DxWinCore\\Win64\\TDxNavLib.dll");
    }
    if (!dll) {
      return false;
    }
    create = reinterpret_cast<NlCreateFn>(
        reinterpret_cast<void*>(GetProcAddress(dll, "NlCreate")));
    close = reinterpret_cast<NlCloseFn>(
        reinterpret_cast<void*>(GetProcAddress(dll, "NlClose")));
    readValue = reinterpret_cast<NlReadValueFn>(
        reinterpret_cast<void*>(GetProcAddress(dll, "NlReadValue")));
    writeValue = reinterpret_cast<NlWriteValueFn>(
        reinterpret_cast<void*>(GetProcAddress(dll, "NlWriteValue")));
    getType = reinterpret_cast<NlGetTypeFn>(
        reinterpret_cast<void*>(GetProcAddress(dll, "NlGetType")));
    if (!create || !close || !readValue || !writeValue) {
      Unload();
      return false;
    }
    return true;
  }

  void Unload() {
    create = nullptr;
    close = nullptr;
    readValue = nullptr;
    writeValue = nullptr;
    getType = nullptr;
    if (dll) {
      FreeLibrary(dll);
      dll = nullptr;
    }
  }
};

}  // namespace navlib
