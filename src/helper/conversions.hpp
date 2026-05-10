#ifndef CONVERSIONS_HPP
#define CONVERSIONS_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include "raylib-cpp.hpp"
#include <coal/fwd.hh>
#include <coal/math/transform.h>

namespace conv {

// ============================================
// Eigen -> Raylib
// ============================================
raylib::Vector3 toRaylib(const Eigen::Vector3f& v);
raylib::Vector3 toRaylib(const Eigen::Vector3d& v);
raylib::Vector4 toRaylib(const Eigen::Quaternionf& q);
raylib::Vector4 toRaylib(const Eigen::Quaterniond& q);
raylib::Matrix toRaylib(const Eigen::Matrix4f& m);

// ============================================
// Raylib -> Eigen
// ============================================
Eigen::Vector3f toEigenVec3f(const raylib::Vector3& v);
Eigen::Vector3d toEigenVec3d(const raylib::Vector3& v);
Eigen::Quaternionf toEigenQuatf(const raylib::Vector4& v);
Eigen::Quaterniond toEigenQuatd(const raylib::Vector4& v);
Eigen::Matrix4f toEigen(const raylib::Matrix& m);

// ============================================
// Eigen -> COAL (COAL uses Eigen types directly)
// ============================================
coal::Vec3s toCOAL(const Eigen::Vector3d& v);
coal::Transform3s toCOALTransform(const Eigen::Vector3d& pos, const Eigen::Quaterniond& rot);
coal::Transform3s toCOALTransform(const Eigen::Vector3d& pos, const Eigen::Matrix3d& rot);

// ============================================
// COAL -> Eigen
// ============================================
Eigen::Vector3d toEigenVec3d(const coal::Vec3s& v);
Eigen::Vector3f toEigenVec3f(const coal::Vec3s& v);

// ============================================
// COAL -> Raylib
// ============================================
raylib::Vector3 toRaylib(const coal::Vec3s& v);

// ============================================
// Raylib -> COAL
// ============================================
coal::Vec3s toCOAL(const raylib::Vector3& v);

// ============================================
// Helpers
// ============================================
struct AxisAngle {
    raylib::Vector3 axis;
    float angle;
};

AxisAngle toAxisAngle(const Eigen::Quaternionf& q);
AxisAngle toAxisAngle(const Eigen::Quaterniond& q);

raylib::Matrix toTransformMatrix(const Eigen::Vector3f& pos, const Eigen::Quaternionf& rot);
raylib::Matrix toTransformMatrix(const Eigen::Vector3d& pos, const Eigen::Quaterniond& rot);

} // namespace conv

#endif