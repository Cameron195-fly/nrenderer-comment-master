#pragma once
#ifndef __RT_STATS_HPP__
#define __RT_STATS_HPP__

// 渲染统计信息（实验三：比较加速前后的性能差异）
// 每个渲染线程维护一份，渲染结束后合并，用于输出求交次数等数据

#include <cstddef>

namespace RayTracing
{
    using namespace std;

    struct RenderStats
    {
        size_t rays          = 0;   // 追踪的光线总数
        size_t primaryRays   = 0;   // 主光线（相机光线）
        size_t shadowRays    = 0;   // 阴影光线
        size_t reflectRays   = 0;   // 反射光线
        size_t refractRays   = 0;   // 折射光线
        size_t primTests     = 0;   // 光线与几何体求交的次数（性能核心指标）
        size_t nodeVisits    = 0;   // KD-Tree 节点访问次数
        size_t boxTests      = 0;   // 包围盒求交次数
        size_t kdNodes       = 0;   // KD-Tree 节点总数
        size_t kdLeaves      = 0;   // KD-Tree 叶节点数
        int    kdDepth       = 0;   // KD-Tree 最大深度

        void reset() {
            *this = RenderStats{};
        }

        void add(const RenderStats& o) {
            rays         += o.rays;
            primaryRays  += o.primaryRays;
            shadowRays   += o.shadowRays;
            reflectRays  += o.reflectRays;
            refractRays  += o.refractRays;
            primTests    += o.primTests;
            nodeVisits   += o.nodeVisits;
            boxTests     += o.boxTests;
        }
    };
}

#endif
