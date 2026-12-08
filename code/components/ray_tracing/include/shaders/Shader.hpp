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
        // 约定说明（重要，踩过坑）：框架既有的 Lambert/Phong 响应是 albedo·cosθ，
        // **省略了 1/π**。这个约定在 DIRECT 里无害（漫反射根本不弹射），但直接搬进
        // 路径追踪会出事：每次漫反射弹射的权重是 albedo·π ≈ 2.29，弹 7 次就是 87 倍，
        // 实测整张图 99.9% 像素饱和、俄罗斯轮盘终止率只剩 5.4%。
        //
        // 所以 PT 模式一律用**物理** BRDF：
        //     f_r = albedo/π，pdf = cosθ/π  =>  weight = f·cos/pdf = albedo ≤ 1（能量守恒）
        // DIRECT 模式仍然用 directLight() 那套非物理响应（保证 M1–M3 的图逐像素可复现）。
        // 两者的亮度差异由**场景侧**弥补：PT 用的场景把光源 IRV 乘 π。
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

        // PT 模式下 NEE 的被积函数：f_r·cosθ（**物理**形式，必须与 pdfBsdf 配对）
        // 默认实现走 directLight()，这对 GGX 是对的（GGX 的 f 本来就是物理的）；
        // Lambert/Phong 必须覆盖成 (albedo/π)·cosθ —— 它们的 directLight() 是框架
        // "省略 1/π"的非物理响应，只允许 DIRECT 积分器使用。
        // 代价：PT 模式下 Phong/Plastic 的高光被忽略（它们的高光不是归一化 BRDF）。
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
