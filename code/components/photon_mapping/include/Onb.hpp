#pragma once
#ifndef __PM_ONB_HPP__
#define __PM_ONB_HPP__

// 局部坐标系（正交基）
// 光子的反射方向、相机的半球采样都在"以法线为 z 轴"的局部坐标系里进行，
// 采样完成后再用 Onb::local 变换回世界坐标。

#include <cmath>

#include "geometry/vec.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    class Onb
    {
    private:
        Vec3 u;   // 局部坐标系 x 轴
        Vec3 v;   // 局部坐标系 y 轴
        Vec3 w;   // 局部坐标系 z 轴（法线方向）

    public:
        explicit Onb(const Vec3& normal)
            : w(glm::normalize(normal))
        {
            // 选一个和 w 不平行的参考向量，构造出另外两个正交基向量
            const Vec3 a = (fabsf(w.x) > 0.9f) ? Vec3{0.f, 1.f, 0.f} : Vec3{1.f, 0.f, 0.f};
            v = glm::normalize(glm::cross(w, a));
            u = glm::cross(w, v);
        }

        // 把局部坐标向量变换到世界坐标
        inline
        Vec3 local(const Vec3& vec) const {
            return vec.x * u + vec.y * v + vec.z * w;
        }
    };

    // 余弦加权采样单位半球（漫反射 BRDF 的重要性采样）
    // 概率密度函数：pdf(w) = cos(theta) / PI
    // 极坐标反演法：r = sqrt(u1)，phi = 2*PI*u2
    inline
    Vec3 cosineSampleHemisphere(float u1, float u2) {
        constexpr float PI2 = 6.28318530717958647692f;
        const float r = sqrtf(u1);
        const float phi = PI2 * u2;
        const float x = r * cosf(phi);
        const float y = r * sinf(phi);
        const float z = sqrtf(max(0.f, 1.f - u1));
        return Vec3{x, y, z};
    }
}

#endif
