#pragma once
#ifndef __RT_RAYTRACER_HPP__
#define __RT_RAYTRACER_HPP__

// 基础光线追踪渲染器（实验三）
//
// 整体流程（对应 PPT 中的"光线追踪总体流程"）：
//   1. 从视点出发，为每个像素发射主光线（可多重采样抗锯齿）；
//   2. 计算光线与场景中物体的最近交点；
//   3. 根据交点法线、材质与光源方向计算颜色（点光源 + 阴影光线）；
//   4. 若表面为镜面或透明介质，递归追踪反射/折射光线；
//   5. 合并多次结果，输出最终像素颜色。
//
// 求交部分可以在"直接遍历所有物体"和"KD-Tree 加速"之间切换，
// 便于比较使用加速结构前后的渲染性能差异。

#include <string>
#include <vector>

#include "Camera.hpp"
#include "EnvMap.hpp"
#include "Random.hpp"
#include "Ray.hpp"
#include "Stats.hpp"
#include "accel/Aabb.hpp"
#include "accel/Bvh.hpp"       // 大作业 A1 · M5：BVH(SAH) 加速结构
#include "accel/KdTree.hpp"
#include "intersections/HitRecord.hpp"
#include "intersections/intersections.hpp"
#include "shaders/Shader.hpp"
#include "shaders/Shaders.hpp"

#include "scene/Scene.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    class RayTracer
    {
    public:
        // 渲染结果：像素数据、宽度、高度
        using RenderResult = tuple<RGBA*, unsigned int, unsigned int>;

    private:
        SharedScene spScene;                // 场景
        Scene& scene;                       // 场景引用
        Camera camera;                      // 相机
        vector<SharedShader> shaderPrograms;// 每个材质一个着色器

        EnvMap envMap;                      // 环境贴图（大作业 A1 · M2，未提供时 valid()==false）

        bool useAccel = false;              // 是否使用加速结构
        bool useBvh   = false;              // 大作业 A1 · M5：true = BVH(SAH)，false = KD-Tree（实验三）
        bool kdUseSah = false;              // M5：KD-Tree 是否改用 SAH 划分（默认中位数，与实验三一致）

        // 大作业 A1 · M6：色彩管理
        int   toneMap  = 0;                 // 0 = legacy clamp+sqrt，1 = ACES filmic + sRGB
        float exposure = 1.f;               // 曝光（线性域，色调映射之前乘）
        bool  saveHdr  = false;             // 是否额外产出线性 HDR 缓冲（写 .pfm 用）
        RGBA* linearPixels = nullptr;       // 线性 HDR 缓冲（saveHdr 时分配，release() 释放）
        KdTree kdTree;                      // KD-Tree 加速结构（实验三）
        Bvh    bvh;                         // BVH(SAH) 加速结构（M5）
        int maxDepth = 4;                   // 最大递归深度
        int samples = 1;                    // 每像素采样数
        unsigned int threadNum = 1;         // 渲染线程数

        // 大作业 A1 · M4：积分器
        //   0 = DIRECT     直接光采样 + 单次递归（M1–M3 的行为，默认）
        //   1 = PATHTRACE  NEE + MIS + 俄罗斯轮盘 + 可命中光源
        int integrator = 0;
        // M4 的三个技术开关：关掉任一项即可出"消融对照图"
        //   ptNee = false -> 不做 NEE，只靠 BSDF 采样撞上光源（仍然无偏，但噪声大）
        //   ptMis = false -> 不做 MIS，光源采样权重恒为 1，BSDF 命中光源的那一侧被丢弃
        //   ptRr  = false -> 不做俄罗斯轮盘，回到"深度硬截断"
        bool ptNee = true;
        bool ptMis = true;
        bool ptRr  = true;

        unsigned int renderWidth = 0;       // 本次渲染的宽度
        unsigned int renderHeight = 0;      // 本次渲染的高度
        double buildTimeMs = 0.0;           // 加速结构构建耗时
        double traceTimeMs = 0.0;           // 光线追踪总耗时

        RenderStats stats;                  // 渲染统计

    public:
        RayTracer(SharedScene spScene, bool useAccel);
        // 大作业 A1 · M5：可选 BVH(SAH)
        RayTracer(SharedScene spScene, bool useAccel, bool useBvh);
        ~RayTracer() = default;

        // 执行渲染（注意：调用前需要先把场景中的物体变换到世界坐标）
        RenderResult render();

        // 释放渲染结果占用的内存
        void release(const RenderResult& r);

        // 渲染统计信息
        inline const RenderStats& getStats() const { return stats; }
        inline bool isAccelerated() const { return useAccel; }
        inline double getBuildTime() const { return buildTimeMs; }
        inline double getTraceTime() const { return traceTimeMs; }
        // 大作业 A1 · M5：让 KD-Tree 用 SAH 划分（与 Bvh 的 SAH 对比用）
        void setKdUseSah(bool v) { kdUseSah = v; }

        // 大作业 A1 · M6：线性 HDR 结果（saveHdr=true 时有效；生命周期由 release() 管理）
        inline const RGBA* getLinearPixels() const { return linearPixels; }

        // 输出性能统计日志
        void logStatistics() const;

    private:
        // 单个渲染线程的任务：负责 offset、offset+step、... 这些行
        void renderTask(RGBA* pixels, int width, int height, int offset, int step, RenderStats& threadStats);

        // 递归追踪一条光线
        // rnd：本线程的随机数发生器，面积光采样与抖动都要用它（M1 新增参数）
        RGB trace(const Ray& ray, int depth, Random& rnd, RenderStats& threadStats);

        // ------------------ 大作业 A1 · M1：多种光源支持 ------------------
        // 直接光照总入口：点光源 / 面积光 / 平行光 / 聚光灯
        Vec3 directLighting(const Vec3& hitPoint, const Vec3& normal, const Vec3& in,
                            const SharedShader& shader, Random& rnd, RenderStats& threadStats);

        // 阴影测试：从 origin 沿 dir 走到 tMax，命中任何物体即判定被遮挡
        // typeCounter 用于按光源类型分别累加阴影光线数
        bool occluded(const Vec3& origin, const Vec3& dir, float tMax,
                      size_t& typeCounter, RenderStats& threadStats);

        // 单个矩形面积光的直接光照估计（分层采样 + 面积→立体角转换）
        Vec3 sampleAreaLight(const AreaLight& light, const Vec3& hitPoint, const Vec3& normal,
                             const Vec3& in, const SharedShader& shader,
                             Random& rnd, RenderStats& threadStats);

        // 求最近交点（根据开关决定是否走 KD-Tree）
        HitRecord closestHit(const Ray& ray, float tMin, float tMax, RenderStats& threadStats);

        // ------------------ 大作业 A1 · M4：路径追踪 ------------------
        // 场景求交结果：物体与"可命中的面积光"一起比较，取最近者
        struct SceneHit
        {
            bool         object  = false;   // 命中普通物体
            HitRecord    record  = {};      // 物体命中记录
            bool         light   = false;   // 命中面积光
            AreaLightHit areaHit = {};      // 面积光命中信息（t / 法线 / 面积）
            int          lightIndex = -1;   // 命中的光源下标
        };

        // 最近交点（把面积光也当成可求交的几何体）
        SceneHit closestHitAll(const Ray& ray, float tMin, float tMax, RenderStats& threadStats);

        // 环境（背景）辐射：有环境贴图查贴图，否则用常量环境光
        RGB envRadiance(const Vec3& dir) const;

        // 路径追踪主循环（迭代式，含俄罗斯轮盘）
        RGB tracePath(const Ray& ray, int depth, Random& rnd, RenderStats& threadStats);

        // 单个顶点的下一事件估计（NEE），面积光走 MIS，delta 光源权重恒为 1
        Vec3 neeMIS(const Vec3& hitPoint, const Vec3& normal, const Vec3& in,
                    const SharedShader& shader, Random& rnd, RenderStats& threadStats);

        // MIS 的 power heuristic（β = 2）：w(A) = pA² / (pA² + pB²)
        // 两个策略的权重仍然满足 w(A) + w(B) = 1，所以估计量无偏。
        //
        // 为什么不用 balance heuristic（β = 1）：在小面积光 + 漫反射的构型里，
        // balance 会给"几乎打不到光源"的 BSDF 策略分配 2%~3% 的份额，而它一旦命中
        // 就贡献掉一整个期望值 —— 实测相对方差 15.3%，比纯 NEE 的 2.9% 还差。
        // 换成 β = 2 后该构型降到 3.0%（与纯 NEE 持平），而 GGX 高光面上
        // "两种策略互补"的收益仍然保留（见 doc/M4 的数值验证一节）。
        static float misWeight(float pdfA, float pdfB) {
            const float a = pdfA * pdfA;
            const float b = pdfB * pdfB;
            const float sum = a + b;
            if (!(sum > 1e-12f)) return 0.f;
            return a / sum;
        }

        // 伽马校正
        RGB gamma(const RGB& rgb) const;

        // 构建加速结构
        void buildAccelerationStructure();

        // 收集参与加速的几何体
        void collectPrimitives(vector<Primitive>& primList) const;
    };
}

#endif
