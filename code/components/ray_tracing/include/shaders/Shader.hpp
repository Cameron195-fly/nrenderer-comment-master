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

    // 以 n 为轴建立正交基（大作业 A1 · M4：漫反射采样要用）
    inline void buildOnb(const Vec3& n, Vec3& t, Vec3& b) {
        const Vec3 helper = (fabsf(n.y) < 0.999f) ? Vec3{0.f, 1.f, 0.f} : Vec3{1.f, 0.f, 0.f};
        t = glm::normalize(glm::cross(helper, n));
        b = glm::cross(n, t);
    }

    // BRDF 重要性采样的结果（大作业 A1 · M3）
    // direction: 采样得到的出射方向（世界坐标，已归一化）
    // weight   : f_r · cosθ / pdf，直接乘到递归追踪的返回值上
    struct BsdfSample
    {
        Vec3 direction = {0.f, 0.f, 1.f};
        RGB  weight    = {0.f, 0.f, 0.f};
        float pdf      = 0.f;
        bool valid     = false;
    };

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

        // 是否为 GGX 微表面材质（大作业 A1 · M3）
        // true 时 trace() 会走"蒙特卡洛估计器"分支：直接光用光源采样，
        // 间接光用 BRDF 重要性采样递归。
        virtual bool isGgx() const { return false; }

        // 按 BRDF 重要性采样一个出射方向（只有 GGX 实现）
        // u1/u2/u3 必须是三个独立的均匀随机数：u1 用来在两瓣之间做选择
        // （漫反射余弦采样 / 镜面 NDF 采样），u2/u3 用于该瓣的方向采样。
        virtual BsdfSample sampleBsdf(const Vec3& in, const Vec3& normal,
                                      float u1, float u2, float u3) const {
            (void)in; (void)normal; (void)u1; (void)u2; (void)u3;
            return BsdfSample{};
        }

        // ---- 大作业 A1 · M4：路径追踪需要的漫反射采样与 pdf ----
        //
        // 约定说明（重要）：框架既有的 Lambert/Phong 响应是 albedo·cosθ，**省略了 1/π**。
        // 为了让 PT 模式与 DIRECT 模式（M1–M3 的图）亮度一致，这里沿用同一套约定：
        // f_r = albedo，按余弦采样时权重 = f·cos/pdf = albedo·π。
        // 代价是"非物理"，但它与框架既有材质一一对应，不会让两套积分器互相矛盾。
        virtual BsdfSample sampleDiffuse(const Vec3& in, const Vec3& normal,
                                         float u1, float u2) const {
            (void)in; (void)normal; (void)u1; (void)u2;
            return BsdfSample{};
        }

        // 采到方向 out 的 pdf（立体角测度），MIS 的 balance heuristic 要用它
        virtual float pdfBsdf(const Vec3& in, const Vec3& out, const Vec3& normal) const {
            (void)in; (void)out; (void)normal;
            return 0.f;
        }

        // PT 模式下 NEE 的被积函数：f_r·cosθ
        // 默认直接用 directLight()；但 Phong/Plastic 的高光只走 NEE、不走 BSDF 采样，
        // 与 pdfBsdf 不配对，所以它们要覆盖成"只有漫反射项"。
        virtual RGB neeIntegrand(const Vec3& in, const Vec3& out, const Vec3& normal) const {
            return directLight(in, out, normal);
        }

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
