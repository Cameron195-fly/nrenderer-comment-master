#pragma once
#ifndef __PM_RENDERER_HPP__
#define __PM_RENDERER_HPP__

// 光子映射渲染器（实验四）
//
// 对应 PPT 第 3 页"将渲染过程分为两个独立的阶段"：
//   阶段一（建图）：从光源出发追踪光子，在漫反射表面记录光照信息 -> PhotonTracer / PhotonMap
//   阶段二（渲染）：
//     * PhotonMappedRender : 从相机出发，直接光照用面光源采样，间接光照查光子图（密度估计）
//     * PhotonSplat        : 把光子图里的光子逐个投影到像素平面，做"光子图可视化输出"
//     * EnergyAudit        : 用 10000~100000 等不同数量的光子重复建图，
//                            统计并验证场景的总能量守恒，同时输出 2x2 的光子图对比

#include <atomic>
#include <string>
#include <tuple>
#include <vector>

#include "Camera.hpp"
#include "Intersecter.hpp"
#include "PhotonMap.hpp"
#include "PhotonTracer.hpp"
#include "Random.hpp"
#include "Ray.hpp"
#include "scene/Scene.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    // 渲染器工作模式
    enum class RenderMode
    {
        PHOTON_MAPPED = 0,   // 使用光子图渲染整幅图像
        PHOTON_SPLAT,        // 光子图可视化（光子点云）
        ENERGY_AUDIT         // 不同光子数量下的能量守恒统计
    };

    // 渲染统计（每个线程一份，渲染结束后合并）
    struct RenderStats
    {
        size_t primaryRays  = 0;   // 相机主光线
        size_t shadowRays   = 0;   // 阴影光线（面光源采样）
        size_t photonQueries = 0;  // 光子图查询次数

        void add(const RenderStats& o) {
            primaryRays   += o.primaryRays;
            shadowRays    += o.shadowRays;
            photonQueries += o.photonQueries;
        }
    };

    class PhotonMappingRenderer
    {
    public:
        using RenderResult = tuple<RGBA*, unsigned int, unsigned int>;

    private:
        SharedScene spScene;              // 场景
        Scene& scene;                     // 场景引用
        Camera camera;                    // 相机
        RenderMode mode;                  // 工作模式
        PhotonTracer tracer;              // 光子追踪器
        SceneIntersecter intersecter;     // 场景求交器

        // 渲染参数
        size_t photonCount = 100000;      // 光子数量
        int photonK = 60;                 // 密度估计用到的近邻光子数
        int maxBounces = 4;               // 光子最大弹射次数
        int samples = 1;                  // 每像素采样数
        unsigned int renderWidth  = 0;
        unsigned int renderHeight = 0;
        unsigned int threadNum = 1;

        // 本次渲染建立的光子图与能量账本
        PhotonMap photonMap;
        EnergyLedger ledger;
        double buildMs = 0.0;             // 建图耗时（毫秒）
        double renderMs = 0.0;            // 渲染耗时（毫秒）

        RenderStats stats;

        // 已经渲染完的扫描行数，用于在主线程之外的监视线程里输出进度
        std::atomic<size_t> renderedRows{0};

    public:
        PhotonMappingRenderer(SharedScene spScene, RenderMode mode);
        ~PhotonMappingRenderer() = default;

        // 执行渲染（调用前需要先把场景中的物体变换到世界坐标）
        RenderResult render();

        // 释放渲染结果
        void release(const RenderResult& r);

        // 便于外部输出统计
        inline const PhotonMap& getPhotonMap() const { return photonMap; }
        inline const EnergyLedger& getLedger() const { return ledger; }
        inline double getBuildTime() const { return buildMs; }
        inline double getRenderTime() const { return renderMs; }
        inline const RenderStats& getStats() const { return stats; }

    private:
        // 建立光子图（多线程发射光子 + 合并 + 建 KD 树）
        void buildPhotonMap(size_t count, PhotonMap& map, EnergyLedger& outLedger, double& msOut);

        // 阶段二：三种输出方式
        void renderPhotonMapped(RGBA* pixels);
        void renderSplat(RGBA* pixels);
        void renderEnergyAudit(RGBA* pixels);

        // 单个渲染线程的任务：负责 offset、offset+step、... 这些扫描行
        void renderTask(RGBA* pixels, int width, int height, int offset, int step, RenderStats& threadStats);

        // 追踪一条相机光线
        RGB trace(const Ray& ray, Random& random, RenderStats& threadStats) const;

        // 直接光照：面光源采样 + 阴影光线
        RGB directLighting(const Vec3& position, const Vec3& normal, const RGB& albedo,
                           Random& random, RenderStats& threadStats) const;

        // 间接光照：查询光子图做密度估计
        RGB indirectLighting(const Vec3& position, const Vec3& normal, const RGB& albedo,
                             RenderStats& threadStats) const;

        // 光子点云可视化：把光子投影到缓冲区（面板区域为 [x0, x0+panelW) x [y0, y0+panelH)）
        void splatPhotons(const PhotonMap& map, vector<Vec3>& buffer, int bufferWidth, int bufferHeight,
                          int x0, int y0, int panelW, int panelH) const;

        // 自动曝光：取非零像素亮度的分位数映射到 0.75
        static float computeExposure(const vector<Vec3>& buffer);

        // 色调映射 + gamma 校正，写入最终像素缓冲区
        static void toneMap(const vector<Vec3>& buffer, RGBA* pixels, int width, int height, float exposure);

        // 日志
        void logPhotonMapInfo() const;
        void logEnergyLedger(size_t count, const PhotonMap& map, const EnergyLedger& energy, double buildTimeMs) const;
    };

    // 伽马校正
    inline
    RGB gammaCorrect(const RGB& rgb) {
        return glm::sqrt(glm::max(rgb, Vec3{0.f, 0.f, 0.f}));
    }

    // 把非法数值（NaN、无穷大）清理成 0
    inline
    float sanitize(float v) {
        if (!std::isfinite(v)) return 0.f;
        if (v < 0.f) return 0.f;
        return v;
    }
}

#endif
