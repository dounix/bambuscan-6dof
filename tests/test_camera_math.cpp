#include "camera_math.h"

#include <cassert>
#include <cmath>
#include <cstdio>

using namespace bambu6dof;

namespace {

constexpr double kPi = 3.14159265358979323846;

bool Near(double a, double b, double tol = 1e-9) {
  return std::fabs(a - b) <= tol;
}

bool NearVec(const Vec3& a, const Vec3& b, double tol = 1e-9) {
  return Near(a.x, b.x, tol) && Near(a.y, b.y, tol) && Near(a.z, b.z, tol);
}

Quat AxisAngleQuat(Vec3 axis, double rad) {
  axis = Normalize(axis);
  const double half = rad * 0.5;
  const double s = std::sin(half);
  return {axis.x * s, axis.y * s, axis.z * s, std::cos(half)};
}

// Simulates OrthographicCamera::GetMatrix() projection of world point pw.
Vec3 ProjectOrthoEye(const OrthoState& o, const Vec3& pw) {
  Vec3 ex, ey, ez;
  QuatToBasis(o.rotate, ex, ey, ez);
  return {
      o.scale * Dot(ex, pw) + o.translate.x,
      o.scale * Dot(ey, pw) + o.translate.y,
      o.scale * Dot(ez, pw) + o.translate.z,
  };
}

void TestObservedBambuPose() {
  // Actual quaternion observed in Bambu Scan clean_pan.log:
  // rotate = (0, 0.707107, 0.707107, 0)
  const double s2 = std::sqrt(0.5);
  const Quat q{0.0, s2, s2, 0.0};
  Vec3 ex, ey, ez;
  QuatToBasis(q, ex, ey, ez);
  assert(NearVec(ex, {-1.0, 0.0, 0.0}, 1e-12));
  assert(NearVec(ey, {0.0, 0.0, 1.0}, 1e-12));
  assert(NearVec(ez, {0.0, 1.0, 0.0}, 1e-12));
  assert(NearVec(Cross(ex, ey), ez, 1e-12));

  const Quat qBack = BasisToQuat(ex, ey, ez, q);
  assert(Near(qBack.x, q.x, 1e-12));
  assert(Near(qBack.y, q.y, 1e-12));
  assert(Near(qBack.z, q.z, 1e-12));
  assert(Near(qBack.w, q.w, 1e-12));
}

void TestOrthoRoundTrip() {
  const BBox bbox{{-50.0, -40.0, -30.0}, {50.0, 40.0, 30.0}, true};
  const double depthOffset = ComputeDepthOffset(bbox);
  assert(depthOffset >= 500.0);

  for (int i = 0; i < 120; ++i) {
    const double yaw = (i * 19.3) * kPi / 180.0;
    const double pitch = ((i % 11) - 5) * 14.0 * kPi / 180.0;
    const double roll = ((i % 7) - 3) * 23.5 * kPi / 180.0;

    Quat q = AxisAngleQuat({0.0, 0.0, 1.0}, yaw);
    q = QuatMultiply(q, AxisAngleQuat({1.0, 0.0, 0.0}, pitch));
    q = QuatMultiply(q, AxisAngleQuat({0.0, 1.0, 0.0}, roll));

    OrthoState orig{};
    orig.scale = 1.5 + 0.35 * (i % 17);
    orig.translate = {
        -120.0 + 13.7 * (i % 19),
        85.0 - 9.2 * (i % 13),
        -40.0 + 3.1 * (i % 23),
    };
    orig.rotate = q;

    const NavCameraFrame nav = OrthoToNavLib(orig, 1440, 900, depthOffset, bbox);
    const OrthoState rt = NavLibToOrtho(nav.cameraMatrix, &nav.extents, 1440, 900,
                                        depthOffset, orig);

    assert(Near(rt.scale, orig.scale, 1e-9));
    assert(NearVec(rt.translate, orig.translate, 1e-9));

    const Vec3 testPt{12.5, -7.25, 31.0};
    const Vec3 eye1 = ProjectOrthoEye(orig, testPt);
    const Vec3 eye2 = ProjectOrthoEye(rt, testPt);
    assert(NearVec(eye1, eye2, 1e-9));
  }
}

void TestSimultaneous6DofTransform() {
  const BBox bbox{{-60.0, -60.0, 0.0}, {60.0, 60.0, 80.0}, true};
  const double depthOffset = ComputeDepthOffset(bbox);

  OrthoState start{};
  start.scale = 10.0;
  start.translate = {25.0, -40.0, -150.0};
  start.rotate = NormalizeQuat({0.15, -0.55, 0.45, 0.68});

  const NavCameraFrame nav0 =
      OrthoToNavLib(start, 1600, 900, depthOffset, bbox);

  // Extract initial camera basis & position
  Vec3 ex0{nav0.cameraMatrix.m[0], nav0.cameraMatrix.m[1], nav0.cameraMatrix.m[2]};
  Vec3 ey0{nav0.cameraMatrix.m[4], nav0.cameraMatrix.m[5], nav0.cameraMatrix.m[6]};
  Vec3 ez0{nav0.cameraMatrix.m[8], nav0.cameraMatrix.m[9], nav0.cameraMatrix.m[10]};
  Vec3 pos0{nav0.cameraMatrix.m[12], nav0.cameraMatrix.m[13], nav0.cameraMatrix.m[14]};

  // Simultaneous 6DOF step in NavLib space:
  // 1) Orbit+roll around a pivot by yaw + pitch + roll
  // 2) Pan in camera X and Y
  // 3) Zoom by factor 1.35 via ViewExtents
  const Vec3 pivot{10.0, -5.0, 30.0};
  const Quat deltaQ = QuatMultiply(
      QuatMultiply(AxisAngleQuat(ey0, 0.35), AxisAngleQuat(ex0, -0.22)),
      AxisAngleQuat(ez0, 0.48));  // non-zero roll!
  Vec3 dqEx, dqEy, dqEz;
  QuatToBasis(deltaQ, dqEx, dqEy, dqEz);
  auto rotateByDelta = [&](const Vec3& v) -> Vec3 {
    // Rotate v by deltaQ: v_rot = q * (v) * q^-1; in our column basis,
    // R(q) has columns (dqEx, dqEy, dqEz) for R_w2c, so R^T = [dqEx; dqEy; dqEz].
    // Wait: let's compute standard Rodrigues rotation directly with deltaQ!
    const Vec3 u{deltaQ.x, deltaQ.y, deltaQ.z};
    const double s = deltaQ.w;
    return u * (2.0 * Dot(u, v)) + v * (s * s - Dot(u, u)) +
           Cross(u, v) * (2.0 * s);
  };

  const Vec3 ex1 = Normalize(rotateByDelta(ex0));
  const Vec3 ey1 = Normalize(rotateByDelta(ey0));
  const Vec3 ez1 = Normalize(Cross(ex1, ey1));
  const Vec3 panWorld = ex1 * 18.0 + ey1 * (-11.5);
  const Vec3 pos1 = pivot + rotateByDelta(pos0 - pivot) + panWorld;

  Mat4 navMat1{};
  navMat1.m[0] = ex1.x; navMat1.m[1] = ex1.y; navMat1.m[2] = ex1.z;
  navMat1.m[4] = ey1.x; navMat1.m[5] = ey1.y; navMat1.m[6] = ey1.z;
  navMat1.m[8] = ez1.x; navMat1.m[9] = ez1.y; navMat1.m[10] = ez1.z;
  navMat1.m[12] = pos1.x; navMat1.m[13] = pos1.y; navMat1.m[14] = pos1.z;

  const double zoomFactor = 1.35;
  NavExtents ext1 = nav0.extents;
  ext1.minX /= zoomFactor;
  ext1.maxX /= zoomFactor;
  ext1.minY /= zoomFactor;
  ext1.maxY /= zoomFactor;

  const OrthoState moved =
      NavLibToOrtho(navMat1, &ext1, 1600, 900, depthOffset, start);

  // Check scale zoomed cleanly
  assert(Near(moved.scale, start.scale * zoomFactor, 1e-8));

  // Check projected screen position of pivot matches analytical camera-space coords
  const Vec3 p0 = pos1 - ez1 * depthOffset;
  const Vec3 expectedEyePivot{
      moved.scale * Dot(pivot - p0, ex1),
      moved.scale * Dot(pivot - p0, ey1),
      moved.scale * Dot(pivot - p0, ez1),
  };
  const Vec3 actualEyePivot = ProjectOrthoEye(moved, pivot);
  assert(NearVec(actualEyePivot, expectedEyePivot, 1e-7));

  // Check roll is preserved (ey1 is NOT forced horizontal!)
  Vec3 chkEx, chkEy, chkEz;
  QuatToBasis(moved.rotate, chkEx, chkEy, chkEz);
  assert(NearVec(chkEx, ex1, 1e-9));
  assert(NearVec(chkEy, ey1, 1e-9));
  assert(NearVec(chkEz, ez1, 1e-9));
}

void TestPerspRoundTrip() {
  const BBox bbox{{-50.0, -50.0, -50.0}, {50.0, 50.0, 50.0}, true};
  PerspState p{};
  p.fovYDeg = 52.5;
  p.nearZ = 0.5;
  p.farZ = 5000.0;
  p.translate = {12.0, -34.0, -250.0};
  p.rotate = NormalizeQuat({0.25, -0.45, 0.65, 0.56});

  const NavCameraFrame nav = PerspToNavLib(p, 1280, 720, bbox);
  const PerspState rt = NavLibToPersp(nav.cameraMatrix, &nav.fovYRad, p);
  assert(Near(rt.fovYDeg, p.fovYDeg, 1e-9));
  assert(NearVec(rt.translate, p.translate, 1e-9));

  Vec3 ex0, ey0, ez0, ex1, ey1, ez1;
  QuatToBasis(p.rotate, ex0, ey0, ez0);
  QuatToBasis(rt.rotate, ex1, ey1, ez1);
  assert(NearVec(ex0, ex1, 1e-9));
  assert(NearVec(ey0, ey1, 1e-9));
  assert(NearVec(ez0, ez1, 1e-9));
}

void TestRayAABB() {
  const BBox box{{-10.0, -20.0, -30.0}, {10.0, 20.0, 30.0}, true};
  Vec3 hit{};

  // Direct hit from outside
  assert(RayIntersectAABB({0.0, 0.0, 100.0}, {0.0, 0.0, -1.0}, box, hit));
  assert(NearVec(hit, {0.0, 0.0, 30.0}, 1e-9));

  // Miss
  assert(!RayIntersectAABB({50.0, 0.0, 100.0}, {0.0, 0.0, -1.0}, box, hit));

  // Behind ray origin
  assert(!RayIntersectAABB({0.0, 0.0, -100.0}, {0.0, 0.0, -1.0}, box, hit));

  // Inside box -> exit face
  assert(RayIntersectAABB({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, box, hit));
  assert(NearVec(hit, {10.0, 0.0, 0.0}, 1e-9));
}

}  // namespace

int main() {
  TestObservedBambuPose();
  TestOrthoRoundTrip();
  TestSimultaneous6DofTransform();
  TestPerspRoundTrip();
  TestRayAABB();
  std::printf("test_camera_math: all tests passed\n");
  return 0;
}
