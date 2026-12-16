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

        // ---- 大作业 A1 · M1：分类别统计阴影光线与面积光采样 ----
        // 面积光一个交点要打 side×side 条阴影光线，单独计数才能说明 M1 的性能代价
        size_t pointShadowRays = 0; // 点光源阴影光线
        size_t areaShadowRays  = 0; // 面积光阴影光线
        size_t dirShadowRays   = 0; // 平行光阴影光线
        size_t spotShadowRays  = 0; // 聚光灯阴影光线
        size_t areaSamples     = 0; // 面积光采样点总数（含被遮挡的）

        // 大作业 A1 · M2：环境贴图（IBL）
        size_t envMissRays  = 0;   // 未命中几何体、查环境贴图的次数
        size_t envDiffuse   = 0;   // 叠加了环境光漫反射项的着色点

        // 大作业 A1 · M3：GGX 蒙特卡洛估计器
        size_t ggxBsdfRays  = 0;   // GGX 表面按 BRDF 采样出的递归光线

        // 大作业 A1 · M5：BVH(SAH) 加速结构
        size_t bvhNodes     = 0;   // BVH 节点总数
        size_t bvhLeaves    = 0;   // BVH 叶节点数
        int    bvhDepth     = 0;   // BVH 最大深度

        // 大作业 A1 · M4：路径追踪（NEE + MIS + 俄罗斯轮盘）
        size_t neeSamples   = 0;   // NEE 采样的光源样本数（含被遮挡的）
        size_t lightHits    = 0;   // BSDF 采样的光线命中面积光的次数（MIS 的 BSDF 侧）
        size_t misLightW    = 0;   // 用 MIS 权重（而非权重 1）累加的光源样本数
        size_t rrTerminated = 0;   // 俄罗斯轮盘终止的路径数
        size_t rrSurvived   = 0;   // 俄罗斯轮盘存活并做了 1/q 补偿的次数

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
            pointShadowRays += o.pointShadowRays;
            areaShadowRays  += o.areaShadowRays;
            dirShadowRays   += o.dirShadowRays;
            spotShadowRays  += o.spotShadowRays;
            areaSamples     += o.areaSamples;
            envMissRays     += o.envMissRays;
            envDiffuse      += o.envDiffuse;
            bvhNodes        += o.bvhNodes;
            bvhLeaves       += o.bvhLeaves;
            bvhDepth         = o.bvhDepth > bvhDepth ? o.bvhDepth : bvhDepth;
            ggxBsdfRays     += o.ggxBsdfRays;
            neeSamples      += o.neeSamples;
            lightHits       += o.lightHits;
            misLightW       += o.misLightW;
            rrTerminated    += o.rrTerminated;
            rrSurvived      += o.rrSurvived;
        }
    };
}

#endif
