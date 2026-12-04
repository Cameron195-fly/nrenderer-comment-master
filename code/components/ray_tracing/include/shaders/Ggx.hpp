#pragma once
#ifndef __RT_GGX_HPP__
#define __RT_GGX_HPP__

// GGX / Cook-Torrance 微表面材质（大作业 A1 · M3）
//
// 与已有的 Lambert / Phong 经验模型不同，这里用的是物理的微表面 BRDF：
//
//     f_r = f_diffuse + f_specular
//     f_spec(V,L) = D(H) · G(V,L) · F(V·H) / (4 (N·V)(N·L))
//
//   D  : Trowbridge-Reitz (GGX) 法线分布   D = α² / (π ((N·H)²(α²-1)+1)²)
//   G  : Smith 遮蔽（GGX 版 G1 的乘积）
//   F  : Schlick 菲涅尔
//   α  : 由感知粗糙度换算 α = roughness²（Disney 约定）
//
// 因为有了"采样 BRDF"的能力，GGX 表面不再用确定性着色 + 镜面递归，
// 而是每个着色点按 BRDF 重要性采样一个方向、乘上 f·cos/pdf 继续递归 —— 
// 也就是从"确定性递归"过渡到"蒙特卡洛估计器"（M4 会在此之上加 NEE + MIS）。
//
// ⚠️ 约定说明：框架既有的 Lambert/Phong 响应是 albedo·cosθ，**省略了 1/π**；
// 这里 GGX 采用物理正确形式（漫反射项带 1/π），所以同样亮度的场景需要把光源
// IRV 乘 π（演示场景已按此设置）。

#include <algorithm>
#include <cmath>

#include "shaders/Shader.hpp"
#include "geometry/vec.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    // 亮度权：只用于决定"两瓣之间采样哪一瓣"的概率，不影响估计的无偏性
    inline float rtLuminance(const RGB& c) {
        return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z;
    }

    class Ggx : public Shader
    {
    private:
        RGB   baseColor  = {0.8f, 0.8f, 0.8f};   // 基础色（漫反射 albedo / 金属的 F0）
        float roughness  = 0.3f;                 // 感知粗糙度 [0,1]
        float metallic   = 1.f;                  // 0 = 绝缘体, 1 = 金属
        RGB   f0Override = {-1.f, -1.f, -1.f};   // 可选：显式给 F0

        inline float alpha() const {
            const float a = roughness * roughness;
            return (a < 1e-3f) ? 1e-3f : a;
        }

        inline RGB f0() const {
            if (f0Override.x >= 0.f) return f0Override;
            const RGB dielectricF0{0.04f, 0.04f, 0.04f};
            return glm::mix(dielectricF0, baseColor, metallic);
        }

        // 法线分布函数（GGX / Trowbridge-Reitz）
        inline float distributionGGX(float NdotH) const {
            const float a = alpha();
            const float a2 = a * a;
            const float d = NdotH * NdotH * (a2 - 1.f) + 1.f;
            return a2 / (3.14159265358979f * d * d);
        }

        // Smith 遮蔽项（单方向）—— 用精确的 GGX 形式而不是 Schlick 近似：
        //   G1(x) = 2 (N·X) / (N·X + sqrt(α² + (1-α²)(N·X)²))
        // 精确形式在 α 较大时更接近能量守恒，白色炉测试的偏差只来自"单次散射"假设。
        inline float geometrySmithG1(float NdotX) const {
            const float a = alpha();
            const float a2 = a * a;
            const float denom = NdotX + sqrtf(a2 + (1.f - a2) * NdotX * NdotX);
            return (2.f * NdotX) / (denom > 1e-8f ? denom : 1e-8f);
        }

        inline float geometrySmith(float NdotV, float NdotL) const {
            return geometrySmithG1(NdotV) * geometrySmithG1(NdotL);
        }

        // Schlick 菲涅尔
        inline RGB fresnelSchlick(float VdotH) const {
            const float m = 1.f - VdotH;
            const float m2 = m * m;
            const float m5 = m2 * m2 * m;
            return f0() + (RGB{1.f} - f0()) * m5;
        }

        // 完整 BRDF（漫反射 + 镜面），不含余弦
        RGB evalBrdf(const Vec3& V, const Vec3& L, const Vec3& N) const;

    public:
        Ggx(Material& mtl, vector<Texture>& textures);

        // 直接光照响应：f_r · (N·L)
        // 框架的 directLighting() 用光源采样调它，因此这里返回完整 BRDF 就能
        // 在直接光里体现出 GGX 高光。
        RGB directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const override;

        // 环境光漫反射项：GGX 的环境光完全由递归路径提供，这里返回 0 避免重复计数
        RGB albedo() const override { return Vec3{0.f}; }

        bool isGgx() const override { return true; }

        // 按 BRDF 重要性采样一个出射方向，返回 f·cos/pdf
        // 采用"两瓣混合采样"：按两瓣的相对能量在高光 NDF 采样与漫反射余弦采样之间选择，
        // pdf 取两瓣的加权和，因此估计量仍然无偏，但绝缘体（漫反射为主）的方差大幅下降。
        BsdfSample sampleBsdf(const Vec3& in, const Vec3& normal,
                              float u1, float u2, float u3) const override;

        // 供测试/报告使用
        inline float getRoughness() const { return roughness; }
        inline float getMetallic() const { return metallic; }

        // ---- 大作业 A1 · M4：MIS 需要"这个方向被 BSDF 采样采到"的 pdf ----
        // 与 sampleBsdf 用的是同一套两瓣混合策略，所以两处必须调用同一个瓣概率函数。
        inline float specularLobeProbability() const {
            const float specE = rtLuminance(f0());
            const float diffE = (1.f - specE) * (1.f - metallic) * rtLuminance(baseColor);
            if (specE + diffE <= 1e-6f) return 0.f;
            return std::min(std::max(specE / (specE + diffE), 0.f), 1.f);
        }

        inline float pdfBsdf(const Vec3& in, const Vec3& out, const Vec3& normal) const override {
            const Vec3 N = glm::normalize(normal);
            const Vec3 V = glm::normalize(in);
            const Vec3 L = glm::normalize(out);
            const float NdotL = glm::dot(N, L);
            if (NdotL <= 0.f) return 0.f;

            const Vec3 Hsum = V + L;
            const float hlen = glm::length(Hsum);
            if (hlen < 1e-6f) return 0.f;
            const Vec3 H = Hsum / hlen;
            const float VdotH = std::max(1e-4f, glm::dot(V, H));
            const float NdotH = std::max(0.f, glm::dot(N, H));
            const float pdfSpec = distributionGGX(NdotH) * NdotH / (4.f * VdotH);
            const float pdfCos = NdotL / 3.14159265358979f;
            const float p = specularLobeProbability();
            return p * pdfSpec + (1.f - p) * pdfCos;
        }
    };
}

#endif
