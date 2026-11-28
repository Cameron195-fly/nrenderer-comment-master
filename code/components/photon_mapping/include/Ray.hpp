#pragma once
#ifndef __PM_RAY_HPP__
#define __PM_RAY_HPP__

// 光线（实验四）
// 光线由起点 origin 和单位方向 direction 组成：p(t) = origin + t * direction
// 光子追踪和相机光线共用同一个结构。

#include <limits>

#include "geometry/vec.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    // 无穷远，表示求交区间没有上限
    constexpr float PM_INFINITY = numeric_limits<float>::infinity();

    // 自相交偏移量：把光线起点沿法线推开一点，避免和自身表面重复求交
    constexpr float PM_EPSILON = 1e-3f;

    struct Ray
    {
        Vec3 origin;      // 起点
        Vec3 direction;   // 方向（单位向量）

        Ray()
            : origin        (0.f, 0.f, 0.f)
            , direction     (0.f, 0.f, 1.f)
        {}

        Ray(const Vec3& o, const Vec3& d)
            : origin        (o)
            , direction     (glm::normalize(d))
        {}

        inline
        Vec3 at(float t) const {
            return origin + t * direction;
        }
    };
}

#endif
