#pragma once
#ifndef __RT_SHADER_HPP__
#define __RT_SHADER_HPP__

// 材质着色器基类（实验三）
// 光线追踪中，材质决定了两个事情：
//   1. 交点处对光源的直接光照响应（漫反射 + 高光）；
//   2. 是否继续递归追踪反射光线 / 折射光线，以及对应的颜色系数。

#include "common/macros.hpp"
#include "geometry/vec.hpp"
#include "scene/Scene.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    constexpr float RT_PI = 3.1415926535898f;

    class Shader
    {
    protected:
        Material& material;                 // 材质数据
        vector<Texture>& textureBuffer;     // 纹理（本实验不使用，保留接口）

    public:
        Shader(Material& mtl, vector<Texture>& textures)
            : material              (mtl)
            , textureBuffer         (textures)
        {}

        virtual ~Shader() = default;

        // 直接光照响应
        // in     : 交点指向视点的单位向量
        // out    : 交点指向光源的单位向量
        // normal : 着色法线（已归一化，且朝向视点一侧）
        virtual RGB directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const = 0;

        // 漫反射反照率：用于叠加环境光（IBL）的漫反射项（大作业 A1 · M2）。
        // 纯镜面 / 纯透射返回 0 —— 它们的环境光来自递归的反射/折射光线。
        virtual RGB albedo() const { return Vec3{1.f, 1.f, 1.f}; }

        // 是否为理想镜面（导体材质）：需要递归追踪反射光线
        virtual bool isMirror() const { return false; }

        // 是否为"没有漫反射项"的材质（纯镜面 / 纯透射）
        // 大作业 A1 · M1：这类材质对任何光源的直接光照响应都恒为 0，
        // 直接跳过可以省下大量面积光采样与阴影光线。
        virtual bool isPureSpecular() const { return false; }

        // 反射率（镜面颜色）
        virtual RGB mirrorColor() const { return Vec3{0.f, 0.f, 0.f}; }

        // 是否为透明介质（玻璃等）：需要同时追踪反射与折射光线
        virtual bool isDielectric() const { return false; }

        // 折射率（介质内部的折射率）
        virtual float ior() const { return 1.f; }

        // 透射衰减颜色
        virtual RGB transmittance() const { return Vec3{1.f, 1.f, 1.f}; }
    };
    SHARE(Shader);
}

#endif
