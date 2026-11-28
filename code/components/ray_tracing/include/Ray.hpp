#pragma once
#ifndef __RT_RAY_HPP__
#define __RT_RAY_HPP__

// 光线定义（实验三：光线追踪与加速算法）
// 光线由起点(origin)与单位方向(direction)组成，p(t) = origin + t * direction

#include <limits>

#include "geometry/vec.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    // 无穷远，用于表示求交区间没有上限
    constexpr float RT_INFINITY = numeric_limits<float>::infinity();

    // 自相交偏移量：把阴影光线/反射光线的起点沿法线方向稍微推开，
    // 避免由于浮点误差让光线立刻与自身表面重新求交
    constexpr float RT_EPSILON = 1e-4f;

    struct Ray
    {
        Vec3 origin;      // 光线起点
        Vec3 direction;   // 光线方向（单位向量）

        Ray()
            : origin        (0.f, 0.f, 0.f)
            , direction     (0.f, 0.f, 1.f)
        {}

        Ray(const Vec3& o, const Vec3& d)
            : origin        (o)
            , direction     (glm::normalize(d))
        {}

        // 求光线上参数为 t 的点
        inline
        Vec3 at(float t) const {
            return origin + t * direction;
        }
    };
}

#endif
