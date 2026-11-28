#pragma once
#ifndef __PM_PHOTON_TRACER_HPP__
#define __PM_PHOTON_TRACER_HPP__

// 光子追踪（实验四：建图阶段）
//
// 对应 PPT 第 4~6 页"全局光子图的构建过程"：
//   1. 基于光源采样，确定发射光线的方向和初始光线的功率
//   2. 光线在场景中迭代，找到交点
//   3. 生成交点处的反射分布 BSDF（漫反射：余弦加权采样）
//   4. 记录反射方向和反射类型，若为漫反射就把光子写入光子图
//   5. 使用俄罗斯轮盘赌判断光子是否被吸收
//   6. 未被吸收则更新下一次迭代的功率与新的光线方向
//
// 除了建图，这里还维护一本"能量账本"：发射的总能量最终只会进入三种去向
//   RR 吸收 / 逃逸出开口 / 达到最大弹射次数被截断，
// 三者之和与发射总能量相等即验证了场景的总能量守恒（实验要求第 3 条）。

#include <cstddef>
#include <vector>

#include "Intersecter.hpp"
#include "Onb.hpp"
#include "PhotonMap.hpp"
#include "Random.hpp"
#include "Ray.hpp"
#include "geometry/vec.hpp"
#include "scene/Scene.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    // 面光源的预处理信息
    struct AreaLightInfo
    {
        Vec3 position;      // 矩形的一个角
        Vec3 u;             // 第一条边向量
        Vec3 v;             // 第二条边向量
        Vec3 normal;        // 发光面的朝向（指向场景内部）
        Vec3 radiance;      // 辐射亮度
        Vec3 power;         // 该光源发射的总功率 = radiance * 面积 * PI
        float area = 0.f;   // 面积
        float prob = 0.f;   // 按功率比例选择该光源的概率
    };

    // 能量账本
    // 用双精度累加：上百万个 float 通量相加时，单精度累加会带来 1e-5 量级的舍入误差，
    // 用 double 可以让"吸收 + 逃逸 + 截断"与发射总能量吻合到 1e-9 量级。
    using EnergyAccum = glm::dvec3;

    struct EnergyLedger
    {
        EnergyAccum emitted   {0.0, 0.0, 0.0};   // 发射的总能量
        EnergyAccum absorbed  {0.0, 0.0, 0.0};   // 被表面吸收的能量（含俄罗斯轮盘赌判定的吸收）
        EnergyAccum escaped   {0.0, 0.0, 0.0};   // 逃逸出场景（穿过康奈尔盒开口）的能量
        EnergyAccum truncated {0.0, 0.0, 0.0};   // 达到最大弹射次数被截断的能量
        EnergyAccum stored    {0.0, 0.0, 0.0};   // 写入光子图的总通量（无偏估计权重）

        size_t photonCount   = 0;   // 发射的光子数
        size_t storedCount   = 0;   // 写入光子图的光子数
        size_t escapedCount  = 0;   // 逃逸光子数
        size_t truncatedCount= 0;   // 截断光子数
        size_t absorbedCount = 0;   // 被吸收光子数

        void reset() { *this = EnergyLedger{}; }

        void add(const EnergyLedger& o) {
            emitted   += o.emitted;
            absorbed  += o.absorbed;
            escaped   += o.escaped;
            truncated += o.truncated;
            stored    += o.stored;
            photonCount    += o.photonCount;
            storedCount    += o.storedCount;
            escapedCount   += o.escapedCount;
            truncatedCount += o.truncatedCount;
            absorbedCount  += o.absorbedCount;
        }

        // 三种去向之和
        EnergyAccum accounted() const { return absorbed + escaped + truncated; }

        // 逐通道计算"去向之和 / 发射总量"的最大相对误差
        double conservationError() const {
            double maxErr = 0.0;
            const EnergyAccum sum = accounted();
            for (int i = 0; i < 3; i++) {
                if (emitted[i] <= 0.0) continue;
                const double err = fabs(sum[i] - emitted[i]) / emitted[i];
                if (err > maxErr) maxErr = err;
            }
            return maxErr;
        }

        // 平均每个光子被记录的次数（包含多次弹射）
        float averageStoredPerPhoton() const {
            return photonCount == 0 ? 0.f : float(storedCount) / float(photonCount);
        }
    };

    // 亮度（用于把 RGB 能量显示成一个数）
    inline
    float luminanceOf(const Vec3& v) {
        return 0.2126f * v.r + 0.7152f * v.g + 0.0722f * v.b;
    }

    inline
    double luminanceOf(const glm::dvec3& v) {
        return 0.2126 * v.r + 0.7152 * v.g + 0.0722 * v.b;
    }

    class PhotonTracer
    {
    public:
        // 俄罗斯轮盘赌的存活概率上下限，避免出现 0 或 1 导致光子永远存活/立刻死亡
        static constexpr float RR_MIN = 0.10f;
        static constexpr float RR_MAX = 0.95f;

    private:
        const Scene& scene;
        SceneIntersecter intersecter;
        vector<AreaLightInfo> lights;     // 所有面光源
        Vec3 totalPower{0.f, 0.f, 0.f};   // 所有面光源的总功率
        vector<RGB> materialAlbedo;       // 每个材质的漫反射反照率

    public:
        explicit PhotonTracer(const Scene& scene, bool transformScene = true);

        // 抛出 count 个光子并追踪。
        // totalPhotonCount 用于把光源总功率平摊到所有光子上（多线程时每个线程
        // 只追踪一部分光子，但每个光子的通量必须按"总光子数"来算）。
        void trace(size_t count, size_t totalPhotonCount, unsigned int seed, int maxBounces,
                   vector<Photon>& photons, EnergyLedger& ledger) const;

        inline const vector<AreaLightInfo>& getLights() const { return lights; }
        inline const Vec3& getTotalPower() const { return totalPower; }
        inline const vector<RGB>& getMaterialAlbedo() const { return materialAlbedo; }

        // 取材质的漫反射反照率（材质类型不是漫反射时也按漫反射处理）
        RGB albedoOf(Handle material) const;
        RGB albedoOf(const HitRecord& record) const;

    private:
        // 从材质里取 diffuseColor（getProperty 不是 const 成员函数，因此传非 const 引用）
        static RGB extractAlbedo(Material& material);
    };
}

#endif