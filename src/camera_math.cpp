#include "camera_math.h"

#include <algorithm>
#include <cmath>

namespace bambu6dof {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kEps = 1e-12;
}  // namespace

Vec3 operator+(const Vec3& a, const Vec3& b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 operator-(const Vec3& a, const Vec3& b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 operator*(const Vec3& a, double s) {
  return {a.x * s, a.y * s, a.z * s};
}

double Dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 Cross(const Vec3& a, const Vec3& b) {
  return {
      a.y * b.z - a.z * b.y,
      a.z * b.x - a.x * b.z,
      a.x * b.y - a.y * b.x,
  };
}

double Length(const Vec3& a) {
  return std::sqrt(Dot(a, a));
}

Vec3 Normalize(const Vec3& a, const Vec3& fallback) {
  const double len = Length(a);
  if (len <= kEps) {
    return fallback;
  }
  return a * (1.0 / len);
}

Quat NormalizeQuat(const Quat& q) {
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (n <= kEps) {
    return {0.0, 0.0, 0.0, 1.0};
  }
  const double inv = 1.0 / n;
  return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

Quat QuatMultiply(const Quat& a, const Quat& b) {
  return {
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

bool OrthonormalizeBasis(Vec3& ex, Vec3& ey, Vec3& ez) {
  const double lx = Length(ex);
  if (lx <= kEps) {
    return false;
  }
  ex = ex * (1.0 / lx);

  ey = ey - ex * Dot(ey, ex);
  const double ly = Length(ey);
  if (ly <= kEps) {
    return false;
  }
  ey = ey * (1.0 / ly);

  ez = Cross(ex, ey);
  const double lz = Length(ez);
  if (lz <= kEps) {
    return false;
  }
  ez = ez * (1.0 / lz);
  return true;
}

void QuatToBasis(const Quat& qIn, Vec3& ex, Vec3& ey, Vec3& ez) {
  const Quat q = NormalizeQuat(qIn);
  const double x = q.x;
  const double y = q.y;
  const double z = q.z;
  const double w = q.w;

  // Column 0, 1, 2 of SceneRenderer's R(q) matrix (0x1800d88f0).
  ex = {
      1.0 - 2.0 * (y * y + z * z),
      2.0 * (x * y - z * w),
      2.0 * (x * z + y * w),
  };
  ey = {
      2.0 * (x * y + z * w),
      1.0 - 2.0 * (x * x + z * z),
      2.0 * (y * z - x * w),
  };
  ez = {
      2.0 * (x * z - y * w),
      2.0 * (y * z + x * w),
      1.0 - 2.0 * (x * x + y * y),
  };
}

Quat BasisToQuat(const Vec3& ex, const Vec3& ey, const Vec3& ez,
                 const Quat& prev) {
  // R has columns ex, ey, ez:
  //   r00 = ex.x, r01 = ey.x, r02 = ez.x
  //   r10 = ex.y, r11 = ey.y, r12 = ez.y
  //   r20 = ex.z, r21 = ey.z, r22 = ez.z
  const double r00 = ex.x, r01 = ey.x, r02 = ez.x;
  const double r10 = ex.y, r11 = ey.y, r12 = ez.y;
  const double r20 = ex.z, r21 = ey.z, r22 = ez.z;

  Quat q{};
  const double trace = r00 + r11 + r22;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (r12 - r21) / s;
    q.y = (r20 - r02) / s;
    q.z = (r01 - r10) / s;
  } else if (r00 > r11 && r00 > r22) {
    const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
    q.w = (r12 - r21) / s;
    q.x = 0.25 * s;
    q.y = (r01 + r10) / s;
    q.z = (r02 + r20) / s;
  } else if (r11 > r22) {
    const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
    q.w = (r20 - r02) / s;
    q.x = (r01 + r10) / s;
    q.y = 0.25 * s;
    q.z = (r12 + r21) / s;
  } else {
    const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
    q.w = (r01 - r10) / s;
    q.x = (r02 + r20) / s;
    q.y = (r12 + r21) / s;
    q.z = 0.25 * s;
  }

  q = NormalizeQuat(q);
  const double dotPrev =
      q.x * prev.x + q.y * prev.y + q.z * prev.z + q.w * prev.w;
  if (dotPrev < 0.0) {
    q.x = -q.x;
    q.y = -q.y;
    q.z = -q.z;
    q.w = -q.w;
  }
  return q;
}

Mat4 BuildWorldToCameraMatrix(const Vec3& ex, const Vec3& ey, const Vec3& ez,
                              const Vec3& translate) {
  Mat4 mat{};
  mat.m[0] = ex.x;
  mat.m[1] = ey.x;
  mat.m[2] = ez.x;
  mat.m[3] = 0.0;

  mat.m[4] = ex.y;
  mat.m[5] = ey.y;
  mat.m[6] = ez.y;
  mat.m[7] = 0.0;

  mat.m[8] = ex.z;
  mat.m[9] = ey.z;
  mat.m[10] = ez.z;
  mat.m[11] = 0.0;

  mat.m[12] = translate.x;
  mat.m[13] = translate.y;
  mat.m[14] = translate.z;
  mat.m[15] = 1.0;
  return mat;
}

double ComputeDepthOffset(const BBox& bbox) {
  if (!bbox.valid) {
    return 500.0;
  }
  const Vec3 diag = bbox.max - bbox.min;
  const double radius = 0.5 * Length(diag);
  return std::max(2.0 * radius, 500.0);
}

namespace {

double ComputeFocusDistance(const Vec3& posNav, const Vec3& ez,
                            const BBox& modelBBox, double fallbackDist) {
  if (!modelBBox.valid) {
    return fallbackDist;
  }
  const Vec3 center = (modelBBox.min + modelBBox.max) * 0.5;
  const Vec3 lookDir = ez * -1.0;
  const double d = Dot(center - posNav, lookDir);
  return d > 1.0 ? d : fallbackDist;
}

}  // namespace

NavCameraFrame OrthoToNavLib(const OrthoState& ortho, int viewW, int viewH,
                             double depthOffset, const BBox& modelBBox) {
  NavCameraFrame frame{};
  frame.isPerspective = false;

  const double w = viewW > 0 ? static_cast<double>(viewW) : 1440.0;
  const double h = viewH > 0 ? static_cast<double>(viewH) : 900.0;
  const double s = std::fabs(ortho.scale) > 1e-9 ? ortho.scale : 1.0;

  Vec3 ex, ey, ez;
  QuatToBasis(ortho.rotate, ex, ey, ez);

  // World point mapped to eye origin (0, 0, 0):
  //   p_0 = -(t_x * ex + t_y * ey + t_z * ez) / s
  const Vec3 p0 =
      (ex * ortho.translate.x + ey * ortho.translate.y + ez * ortho.translate.z) *
      (-1.0 / s);
  const Vec3 posNav = p0 + ez * depthOffset;

  frame.cameraMatrix.m[0] = ex.x;
  frame.cameraMatrix.m[1] = ex.y;
  frame.cameraMatrix.m[2] = ex.z;
  frame.cameraMatrix.m[3] = 0.0;

  frame.cameraMatrix.m[4] = ey.x;
  frame.cameraMatrix.m[5] = ey.y;
  frame.cameraMatrix.m[6] = ey.z;
  frame.cameraMatrix.m[7] = 0.0;

  frame.cameraMatrix.m[8] = ez.x;
  frame.cameraMatrix.m[9] = ez.y;
  frame.cameraMatrix.m[10] = ez.z;
  frame.cameraMatrix.m[11] = 0.0;

  frame.cameraMatrix.m[12] = posNav.x;
  frame.cameraMatrix.m[13] = posNav.y;
  frame.cameraMatrix.m[14] = posNav.z;
  frame.cameraMatrix.m[15] = 1.0;

  const double halfW = w / (2.0 * s);
  const double halfH = h / (2.0 * s);
  frame.extents.minX = -halfW;
  frame.extents.maxX = halfW;
  frame.extents.minY = -halfH;
  frame.extents.maxY = halfH;
  frame.extents.minZ = -100000.0;
  frame.extents.maxZ = 100000.0;

  frame.focusDistance =
      ComputeFocusDistance(posNav, ez, modelBBox, depthOffset);
  return frame;
}

OrthoState NavLibToOrtho(const Mat4& navCamMatrix, const NavExtents* newExtents,
                         int viewW, int viewH, double depthOffset,
                         const OrthoState& prevOrtho) {
  OrthoState out = prevOrtho;

  Vec3 ex{navCamMatrix.m[0], navCamMatrix.m[1], navCamMatrix.m[2]};
  Vec3 ey{navCamMatrix.m[4], navCamMatrix.m[5], navCamMatrix.m[6]};
  Vec3 ez{navCamMatrix.m[8], navCamMatrix.m[9], navCamMatrix.m[10]};
  if (!OrthonormalizeBasis(ex, ey, ez)) {
    QuatToBasis(prevOrtho.rotate, ex, ey, ez);
  }

  out.rotate = BasisToQuat(ex, ey, ez, prevOrtho.rotate);

  const double w = viewW > 0 ? static_cast<double>(viewW) : 1440.0;
  const double h = viewH > 0 ? static_cast<double>(viewH) : 900.0;

  double centerOffsetX = 0.0;
  double centerOffsetY = 0.0;
  if (newExtents) {
    const double extW = newExtents->maxX - newExtents->minX;
    const double extH = newExtents->maxY - newExtents->minY;
    double scaleSum = 0.0;
    int scaleCount = 0;
    if (extW > 1e-9) {
      scaleSum += w / extW;
      ++scaleCount;
    }
    if (extH > 1e-9) {
      scaleSum += h / extH;
      ++scaleCount;
    }
    if (scaleCount > 0) {
      out.scale = std::clamp(scaleSum / scaleCount, 1e-4, 1e6);
    }
    centerOffsetX = 0.5 * (newExtents->minX + newExtents->maxX);
    centerOffsetY = 0.5 * (newExtents->minY + newExtents->maxY);
  }

  const Vec3 posNav{navCamMatrix.m[12], navCamMatrix.m[13], navCamMatrix.m[14]};
  const Vec3 p0 =
      posNav - ez * depthOffset + ex * centerOffsetX + ey * centerOffsetY;

  out.translate.x = -out.scale * Dot(p0, ex);
  out.translate.y = -out.scale * Dot(p0, ey);
  out.translate.z = -out.scale * Dot(p0, ez);
  return out;
}

NavCameraFrame PerspToNavLib(const PerspState& persp, int viewW, int viewH,
                             const BBox& modelBBox) {
  NavCameraFrame frame{};
  frame.isPerspective = true;

  Vec3 ex, ey, ez;
  QuatToBasis(persp.rotate, ex, ey, ez);

  const Vec3 posWorld =
      (ex * persp.translate.x + ey * persp.translate.y + ez * persp.translate.z) *
      -1.0;

  frame.cameraMatrix.m[0] = ex.x;
  frame.cameraMatrix.m[1] = ex.y;
  frame.cameraMatrix.m[2] = ex.z;
  frame.cameraMatrix.m[3] = 0.0;

  frame.cameraMatrix.m[4] = ey.x;
  frame.cameraMatrix.m[5] = ey.y;
  frame.cameraMatrix.m[6] = ey.z;
  frame.cameraMatrix.m[7] = 0.0;

  frame.cameraMatrix.m[8] = ez.x;
  frame.cameraMatrix.m[9] = ez.y;
  frame.cameraMatrix.m[10] = ez.z;
  frame.cameraMatrix.m[11] = 0.0;

  frame.cameraMatrix.m[12] = posWorld.x;
  frame.cameraMatrix.m[13] = posWorld.y;
  frame.cameraMatrix.m[14] = posWorld.z;
  frame.cameraMatrix.m[15] = 1.0;

  const double fovRad = std::clamp(persp.fovYDeg, 1.0, 175.0) * kDegToRad;
  frame.fovYRad = fovRad;

  const double w = viewW > 0 ? static_cast<double>(viewW) : 1440.0;
  const double h = viewH > 0 ? static_cast<double>(viewH) : 900.0;
  const double aspect = w / h;
  const double nearZ = persp.nearZ > 1e-6 ? persp.nearZ : 0.1;
  const double farZ = persp.farZ > nearZ ? persp.farZ : 10000.0;
  const double halfH = std::tan(fovRad * 0.5) * nearZ;
  const double halfW = halfH * aspect;

  frame.extents.minX = -halfW;
  frame.extents.maxX = halfW;
  frame.extents.minY = -halfH;
  frame.extents.maxY = halfH;
  frame.extents.minZ = -farZ;
  frame.extents.maxZ = nearZ;

  frame.focusDistance = ComputeFocusDistance(posWorld, ez, modelBBox, 200.0);
  return frame;
}

PerspState NavLibToPersp(const Mat4& navCamMatrix, const double* newFovYRad,
                         const PerspState& prevPersp) {
  PerspState out = prevPersp;

  Vec3 ex{navCamMatrix.m[0], navCamMatrix.m[1], navCamMatrix.m[2]};
  Vec3 ey{navCamMatrix.m[4], navCamMatrix.m[5], navCamMatrix.m[6]};
  Vec3 ez{navCamMatrix.m[8], navCamMatrix.m[9], navCamMatrix.m[10]};
  if (!OrthonormalizeBasis(ex, ey, ez)) {
    QuatToBasis(prevPersp.rotate, ex, ey, ez);
  }

  out.rotate = BasisToQuat(ex, ey, ez, prevPersp.rotate);

  const Vec3 posWorld{navCamMatrix.m[12], navCamMatrix.m[13], navCamMatrix.m[14]};
  out.translate.x = -Dot(posWorld, ex);
  out.translate.y = -Dot(posWorld, ey);
  out.translate.z = -Dot(posWorld, ez);

  if (newFovYRad) {
    out.fovYDeg = std::clamp((*newFovYRad) * kRadToDeg, 1.0, 175.0);
  }
  return out;
}

bool RayIntersectAABB(const Vec3& origin, const Vec3& dir, const BBox& bbox,
                      Vec3& hitPoint) {
  if (!bbox.valid) {
    return false;
  }
  const double dLen = Length(dir);
  if (dLen <= kEps) {
    return false;
  }
  const Vec3 d = dir * (1.0 / dLen);

  double tMin = -1e30;
  double tMax = 1e30;

  auto slab = [&](double o, double v, double bmin, double bmax) -> bool {
    if (std::fabs(v) <= 1e-12) {
      return o >= bmin && o <= bmax;
    }
    double t1 = (bmin - o) / v;
    double t2 = (bmax - o) / v;
    if (t1 > t2) {
      std::swap(t1, t2);
    }
    tMin = std::max(tMin, t1);
    tMax = std::min(tMax, t2);
    return tMin <= tMax;
  };

  if (!slab(origin.x, d.x, bbox.min.x, bbox.max.x) ||
      !slab(origin.y, d.y, bbox.min.y, bbox.max.y) ||
      !slab(origin.z, d.z, bbox.min.z, bbox.max.z)) {
    return false;
  }
  if (tMax < 0.0) {
    return false;
  }
  const double tHit = tMin >= 0.0 ? tMin : tMax;
  hitPoint = origin + d * tHit;
  return true;
}

}  // namespace bambu6dof
