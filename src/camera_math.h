#pragma once

#include <array>
#include <cstdint>

namespace bambu6dof {

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// Quaternion stored in (x, y, z, w) order matching sr::Quat.
struct Quat {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
};

// 4x4 matrix stored as 16 doubles in row-vector / OpenGL column-major memory
// layout: row r occupies indices [4*r + 0 .. 4*r + 3].
struct Mat4 {
  double m[16] = {
      1.0, 0.0, 0.0, 0.0,
      0.0, 1.0, 0.0, 0.0,
      0.0, 0.0, 1.0, 0.0,
      0.0, 0.0, 0.0, 1.0,
  };
};

struct BBox {
  Vec3 min{};
  Vec3 max{};
  bool valid = false;
};

struct OrthoState {
  double scale = 1.0;
  Vec3 translate{};
  Quat rotate{};
};

struct PerspState {
  double fovYDeg = 45.0;
  double nearZ = 0.1;
  double farZ = 10000.0;
  Vec3 translate{};
  Quat rotate{};
};

struct NavExtents {
  double minX = -100.0;
  double minY = -100.0;
  double minZ = -100000.0;
  double maxX = 100.0;
  double maxY = 100.0;
  double maxZ = 100000.0;
};

struct NavCameraFrame {
  Mat4 cameraMatrix{};  // Camera-to-world affine matrix (row vectors)
  NavExtents extents{};
  double fovYRad = 0.7853981633974483;
  double focusDistance = 200.0;
  bool isPerspective = false;
};

// Basic vector helpers
Vec3 operator+(const Vec3& a, const Vec3& b);
Vec3 operator-(const Vec3& a, const Vec3& b);
Vec3 operator*(const Vec3& a, double s);
double Dot(const Vec3& a, const Vec3& b);
Vec3 Cross(const Vec3& a, const Vec3& b);
double Length(const Vec3& a);
Vec3 Normalize(const Vec3& a, const Vec3& fallback = {0.0, 0.0, 1.0});

// Quaternion helpers
Quat NormalizeQuat(const Quat& q);
Quat QuatMultiply(const Quat& a, const Quat& b);

// Orthonormalizes right-handed basis (ex, ey, ez). Returns false if degenerate.
bool OrthonormalizeBasis(Vec3& ex, Vec3& ey, Vec3& ez);

// Extracts camera basis vectors (ex = right, ey = up, ez = back/+Z_eye) in
// world space from sr::OrthographicCamera / sr::PerspectiveCamera quaternion.
// Matches SceneRenderer.dll 0x1800d88f0 exact column layout:
//   p_eye = s * [dot(ex, p_w), dot(ey, p_w), dot(ez, p_w)] + t.
void QuatToBasis(const Quat& q, Vec3& ex, Vec3& ey, Vec3& ez);

// Converts orthonormal basis (ex, ey, ez) back to a unit quaternion matching
// SceneRenderer.dll 0x180076120. Enforces sign continuity with prev.
Quat BasisToQuat(const Vec3& ex, const Vec3& ey, const Vec3& ez,
                 const Quat& prev = {0.0, 0.0, 0.0, 1.0});

// Builds a world-to-camera matrix R(q) * T(t) matching PerspectiveCamera::GetMatrix.
Mat4 BuildWorldToCameraMatrix(const Vec3& ex, const Vec3& ey, const Vec3& ez,
                              const Vec3& translate);

// Computes recommended NavLib depth offset from a model bounding box.
double ComputeDepthOffset(const BBox& bbox);

// Converts live OrthographicCamera state into NavLib camera matrix & view extents.
NavCameraFrame OrthoToNavLib(const OrthoState& ortho, int viewW, int viewH,
                             double depthOffset, const BBox& modelBBox);

// Converts NavLib camera matrix + optional view extents back to OrthographicCamera state.
OrthoState NavLibToOrtho(const Mat4& navCamMatrix, const NavExtents* newExtents,
                         int viewW, int viewH, double depthOffset,
                         const OrthoState& prevOrtho);

// Converts live PerspectiveCamera state into NavLib camera matrix & FOV.
NavCameraFrame PerspToNavLib(const PerspState& persp, int viewW, int viewH,
                             const BBox& modelBBox);

// Converts NavLib camera matrix + optional FOV back to PerspectiveCamera state.
PerspState NavLibToPersp(const Mat4& navCamMatrix, const double* newFovYRad,
                         const PerspState& prevPersp);

// Analytical ray-AABB intersection (slab test). Returns true and sets hitPoint
// to the closest intersection with t >= 0.
bool RayIntersectAABB(const Vec3& origin, const Vec3& dir, const BBox& bbox,
                      Vec3& hitPoint);

}  // namespace bambu6dof
