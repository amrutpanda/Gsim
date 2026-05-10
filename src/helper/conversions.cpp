#include "conversions.hpp"

namespace conv {

// ============================================
// Eigen -> Raylib
// ============================================

raylib::Vector3 toRaylib(const Eigen::Vector3f& v) 
{
    return raylib::Vector3(v.x(), v.z(), v.y());
}

raylib::Vector3 toRaylib(const Eigen::Vector3d& v) 
{
    return raylib::Vector3(
        static_cast<float>(v.x()),
        static_cast<float>(v.z()),
        static_cast<float>(v.y())
    );
}

raylib::Vector4 toRaylib(const Eigen::Quaternionf& q) 
{
    return raylib::Vector4{q.x(), q.z(), q.y(), q.w()};
}

raylib::Vector4 toRaylib(const Eigen::Quaterniond& q) 
{
    return raylib::Vector4{
        static_cast<float>(q.x()),
        static_cast<float>(q.z()),
        static_cast<float>(q.y()),
        static_cast<float>(q.w())
    };
}

raylib::Matrix toRaylib(const Eigen::Matrix4f& m) 
{
    raylib::Matrix result;
    result.m0  = m(0,0); result.m1  = m(1,0); result.m2  = m(2,0); result.m3  = m(3,0);
    result.m4  = m(0,1); result.m5  = m(1,1); result.m6  = m(2,1); result.m7  = m(3,1);
    result.m8  = m(0,2); result.m9  = m(1,2); result.m10 = m(2,2); result.m11 = m(3,2);
    result.m12 = m(0,3); result.m13 = m(1,3); result.m14 = m(2,3); result.m15 = m(3,3);
    return result;
}

// ============================================
// Raylib -> Eigen
// ============================================

Eigen::Vector3f toEigenVec3f(const raylib::Vector3& v) 
{
    return Eigen::Vector3f(v.x, v.y, v.z);
}

Eigen::Vector3d toEigenVec3d(const raylib::Vector3& v) 
{
    return Eigen::Vector3d(v.x, v.z, v.y);
}

Eigen::Quaternionf toEigenQuatf(const raylib::Vector4& v) 
{
    return Eigen::Quaternionf(v.w, v.x, v.z, v.y);
}

Eigen::Quaterniond toEigenQuatd(const raylib::Vector4& v) 
{
    return Eigen::Quaterniond(v.w, v.x, v.z, v.y);
}

Eigen::Matrix4f toEigen(const raylib::Matrix& m) 
{
    Eigen::Matrix4f result;
    result(0,0) = m.m0;  result(1,0) = m.m1;  result(2,0) = m.m2;  result(3,0) = m.m3;
    result(0,1) = m.m4;  result(1,1) = m.m5;  result(2,1) = m.m6;  result(3,1) = m.m7;
    result(0,2) = m.m8;  result(1,2) = m.m9;  result(2,2) = m.m10; result(3,2) = m.m11;
    result(0,3) = m.m12; result(1,3) = m.m13; result(2,3) = m.m14; result(3,3) = m.m15;
    return result;
}

// ============================================
// Eigen -> COAL
// ============================================

coal::Vec3s toCOAL(const Eigen::Vector3d& v) 
{
    return coal::Vec3s(v.x(), v.y(), v.z());
}

coal::Transform3s toCOALTransform(const Eigen::Vector3d& pos, const Eigen::Quaterniond& rot) 
{
    coal::Matrix3s rotMat = rot.toRotationMatrix();
    return coal::Transform3s(rotMat, toCOAL(pos));
}

coal::Transform3s toCOALTransform(const Eigen::Vector3d& pos, const Eigen::Matrix3d& rot) 
{
    return coal::Transform3s(rot, toCOAL(pos));
}

// ============================================
// COAL -> Eigen
// ============================================

Eigen::Vector3d toEigenVec3d(const coal::Vec3s& v) 
{
    return Eigen::Vector3d(v[0], v[1], v[2]);
}

Eigen::Vector3f toEigenVec3f(const coal::Vec3s& v) 
{
    return Eigen::Vector3f(
        static_cast<float>(v[0]),
        static_cast<float>(v[1]),
        static_cast<float>(v[2])
    );
}

// ============================================
// COAL -> Raylib
// ============================================

// raylib::Vector3 toRaylib(const coal::Vec3s& v) 
// {
//     return raylib::Vector3(
//         static_cast<float>(v[0]),
//         static_cast<float>(v[1]),
//         static_cast<float>(v[2])
//     );
// }

// ============================================
// Raylib -> COAL
// ============================================

coal::Vec3s toCOAL(const raylib::Vector3& v) 
{
    return coal::Vec3s(v.x, v.y, v.z);
}

// ============================================
// Helpers
// ============================================

AxisAngle toAxisAngle(const Eigen::Quaternionf& q) 
{
    Eigen::AngleAxisf aa(q);
    return {
        raylib::Vector3(aa.axis().x(), aa.axis().y(), aa.axis().z()),
        aa.angle() * RAD2DEG
    };
}

AxisAngle toAxisAngle(const Eigen::Quaterniond& q)
{
    Eigen::AngleAxisd aa(q);
    return {
        raylib::Vector3(
            static_cast<float>(aa.axis().x()),
            static_cast<float>(aa.axis().y()),
            static_cast<float>(aa.axis().z())
        ),
        static_cast<float>(aa.angle()) * RAD2DEG
    };
}

raylib::Matrix toTransformMatrix(const Eigen::Vector3f& pos, const Eigen::Quaternionf& rot) 
{
    Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
    m.block<3,3>(0,0) = rot.toRotationMatrix();
    m.block<3,1>(0,3) = pos;
    return toRaylib(m);
}

raylib::Matrix toTransformMatrix(const Eigen::Vector3d& pos, const Eigen::Quaterniond& rot) 
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.block<3,3>(0,0) = rot.toRotationMatrix();
    m.block<3,1>(0,3) = pos;
    Eigen::Matrix4f mf = m.cast<float>();
    return toRaylib(mf);
}

} // namespace conv