#pragma once
#ifndef __RT_ENV_MAP_HPP__
#define __RT_ENV_MAP_HPP__

// 环境贴图（IBL）—— 大作业 A1 · M2
//
// 提供两件事：
//   1. 按方向采样环境贴图（球面映射 + 双线性插值，sRGB -> 线性）；
//   2. 预计算一张很小的"漫反射辐照度贴图"，用于给漫反射表面叠环境光。
//
// 关于辐照度的约定：预计算表里存的是 E/π（即"白炉环境下等于 1"的量），
// 这样着色时只要乘上材质反照率即可：
//        L_out = albedo * diffuseLight(n)
// 物理上 L_out = (albedo/π) * E = albedo * (E/π)，两边一致。
//
// 预计算用余弦加权半球采样：pdf = cosθ/π，于是
//        (1/N) Σ L(wi)  就是  E/π
// 均匀环境 L=1 时结果恰好为 1，可用它做正确性自检。

#include <cmath>
#include <random>
#include <vector>

#include "Ray.hpp"
#include "geometry/vec.hpp"
#include "scene/Texture.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    class EnvMap
    {
    public:
        const Texture* tex = nullptr;   // 指向 scene.textures 里的元素
        int width = 0;
        int height = 0;

        inline bool valid() const {
            return tex != nullptr && tex->rgba != nullptr && width > 0 && height > 0;
        }

        // 方向 -> 球面 UV（u 横向 0..1 环绕，v 纵向 0..1，v=0 为 +Y 天顶）
        static inline void dirToUv(const Vec3& d, float& u, float& v) {
            const float PI = 3.14159265358979f;
            u = atan2f(d.z, d.x) / (2.f * PI) + 0.5f;
            const float y = glm::clamp(d.y, -1.f, 1.f);
            v = acosf(y) / PI;
        }

        // sRGB -> 线性（贴图是 jpg，按显示空间存；照明必须在线上空间算）
        static inline float srgbToLinear(float c) {
            if (c <= 0.04045f) return c / 12.92f;
            return powf((c + 0.055f) / 1.055f, 2.4f);
        }

        // 双线性采样（u 环绕、v 夹紧），返回线性空间颜色
        inline RGB sample(const Vec3& dir) const {
            if (!valid()) return Vec3{0.f};

            float u, v;
            dirToUv(glm::normalize(dir), u, v);

            // 像素中心对齐
            float fx = u * (float)width - 0.5f;
            float fy = v * (float)height - 0.5f;

            int x0 = (int)floorf(fx);
            int y0 = (int)floorf(fy);
            const float tx = fx - (float)x0;
            const float ty = fy - (float)y0;

            // u 方向环绕，v 方向夹紧
            auto wrapX = [&](int x) {
                x %= width;
                if (x < 0) x += width;
                return x;
            };
            auto clampY = [&](int y) {
                if (y < 0) return 0;
                if (y >= height) return height - 1;
                return y;
            };

            const int x1 = wrapX(x0 + 1);
            const int y1 = clampY(y0 + 1);
            x0 = wrapX(x0);
            y0 = clampY(y0);

            auto texel = [&](int x, int y) -> RGB {
                const RGBA& c = tex->rgba[(size_t)y * width + x];
                return Vec3{srgbToLinear(c.r), srgbToLinear(c.g), srgbToLinear(c.b)};
            };

            const RGB c00 = texel(x0, y0);
            const RGB c10 = texel(x1, y0);
            const RGB c01 = texel(x0, y1);
            const RGB c11 = texel(x1, y1);

            return glm::mix(glm::mix(c00, c10, tx), glm::mix(c01, c11, tx), ty);
        }

        // ------------------------- 漫反射辐照度（E/π） -------------------------
        // 预计算 nu x nv 的方向网格；查询时双线性插值
        void buildIrradiance(int nu = 16, int nv = 8, int samplesPerCell = 512, unsigned int seed = 20240517u) {
            irrU = nu;
            irrV = nv;
            irradianceMap.assign((size_t)nu * nv, Vec3{0.f});
            if (!valid()) return;

            mt19937 rng(seed);
            uniform_real_distribution<float> uni(0.f, 1.f);
            const float PI = 3.14159265358979f;

            for (int iy = 0; iy < nv; iy++) {
                for (int ix = 0; ix < nu; ix++) {
                    // 该格中心方向：与 sample() 的映射保持一致
                    const float u = ((float)ix + 0.5f) / (float)nu;
                    const float v = ((float)iy + 0.5f) / (float)nv;
                    const float phi = (u - 0.5f) * 2.f * PI;
                    const float theta = v * PI;
                    const Vec3 n{ sinf(theta) * cosf(phi), cosf(theta), sinf(theta) * sinf(phi) };

                    // 以 n 为轴的切空间
                    const Vec3 helper = (fabsf(n.y) < 0.999f) ? Vec3{0.f, 1.f, 0.f} : Vec3{1.f, 0.f, 0.f};
                    const Vec3 t = glm::normalize(glm::cross(helper, n));
                    const Vec3 b = glm::cross(n, t);

                    Vec3 sum{0.f};
                    for (int k = 0; k < samplesPerCell; k++) {
                        // 余弦加权半球采样
                        const float xi1 = uni(rng);
                        const float xi2 = uni(rng);
                        const float r = sqrtf(xi1);
                        const float a = 2.f * PI * xi2;
                        const Vec3 local{ r * cosf(a), r * sinf(a), sqrtf(max(0.f, 1.f - xi1)) };
                        const Vec3 wi = glm::normalize(t * local.x + b * local.y + n * local.z);
                        sum += sample(wi);
                    }
                    irradianceMap[(size_t)iy * nu + ix] = sum / (float)samplesPerCell;
                }
            }
        }

        // 查询漫反射环境光（返回 E/π）
        inline RGB diffuseLight(const Vec3& normal) const {
            if (irradianceMap.empty()) return Vec3{0.f};

            float u, v;
            dirToUv(glm::normalize(normal), u, v);

            const float fx = u * (float)irrU - 0.5f;
            const float fy = v * (float)irrV - 0.5f;
            int x0 = (int)floorf(fx);
            int y0 = (int)floorf(fy);
            const float tx = fx - (float)x0;
            const float ty = fy - (float)y0;

            auto wrapX = [&](int x) {
                x %= irrU;
                if (x < 0) x += irrU;
                return x;
            };
            auto clampY = [&](int y) {
                if (y < 0) return 0;
                if (y >= irrV) return irrV - 1;
                return y;
            };

            const int x1 = wrapX(x0 + 1);
            const int y1 = clampY(y0 + 1);
            x0 = wrapX(x0);
            y0 = clampY(y0);

            auto at = [&](int x, int y) { return irradianceMap[(size_t)y * irrU + x]; };
            return glm::mix(glm::mix(at(x0, y0), at(x1, y0), tx),
                            glm::mix(at(x0, y1), at(x1, y1), tx), ty);
        }

        inline size_t irradianceCells() const { return irradianceMap.size(); }

    private:
        vector<RGB> irradianceMap;   // E/π，按方向网格存放
        int irrU = 0;
        int irrV = 0;
    };
}

#endif
