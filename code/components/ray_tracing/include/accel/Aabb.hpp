#pragma once
#ifndef __RT_AABB_HPP__
#define __RT_AABB_HPP__

// 轴对齐包围盒 AABB（实验三：KD-Tree 的节点包围盒）
// 提供：扩大包围盒、求中心/半径/表面积、光线与包围盒求交（slab 算法）

#include <cmath>

#include "Ray.hpp"
#include "geometry/vec.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    struct Aabb
    {
        Vec3 minPoint;   // 最小角点
        Vec3 maxPoint;   // 最大角点

        Aabb()
            : minPoint      (RT_INFINITY, RT_INFINITY, RT_INFINITY)
            , maxPoint      (-RT_INFINITY, -RT_INFINITY, -RT_INFINITY)
        {}

        Aabb(const Vec3& minP, const Vec3& maxP)
            : minPoint      (minP)
            , maxPoint      (maxP)
        {}

        // 包围盒是否有效（至少包含一个点）
        inline bool valid() const {
            return minPoint.x <= maxPoint.x
                && minPoint.y <= maxPoint.y
                && minPoint.z <= maxPoint.z;
        }

        // 用一个点扩大包围盒
        inline void expand(const Vec3& p) {
            for (int i = 0; i < 3; i++) {
                if (p[i] < minPoint[i]) minPoint[i] = p[i];
                if (p[i] > maxPoint[i]) maxPoint[i] = p[i];
            }
        }

        // 用另一个包围盒扩大自己
        inline void expand(const Aabb& b) {
            if (!b.valid()) return;
            expand(b.minPoint);
            expand(b.maxPoint);
        }

        // 中心点
        inline Vec3 center() const {
            return 0.5f * (minPoint + maxPoint);
        }

        // 三个方向的尺寸
        inline Vec3 extent() const {
            return maxPoint - minPoint;
        }

        // 包围盒表面积（SAH 代价函数要用到）
        inline float surfaceArea() const {
            if (!valid()) return 0.f;
            auto e = extent();
            return 2.f * (e.x * e.y + e.y * e.z + e.z * e.x);
        }

        // 最长轴（0:x, 1:y, 2:z）
        inline int longestAxis() const {
            auto e = extent();
            if (e.x >= e.y && e.x >= e.z) return 0;
            if (e.y >= e.z) return 1;
            return 2;
        }

        // 光线与包围盒求交（slab 算法）
        // 返回是否相交；tNear / tFar 为进入、离开包围盒的参数
        bool intersect(const Ray& ray, float tMin, float tMax, float& tNear, float& tFar) const {
            float nearT = tMin;
            float farT  = tMax;
            for (int i = 0; i < 3; i++) {
                const float o = ray.origin[i];
                const float d = ray.direction[i];
                // 光线与该轴平行：只需要判断起点是否在平板内
                if (fabsf(d) < 1e-8f) {
                    if (o < minPoint[i] || o > maxPoint[i]) return false;
                    continue;
                }
                const float inv = 1.f / d;
                float t1 = (minPoint[i] - o) * inv;
                float t2 = (maxPoint[i] - o) * inv;
                if (t1 > t2) {
                    float tmp = t1;
                    t1 = t2;
                    t2 = tmp;
                }
                if (t1 > nearT) nearT = t1;
                if (t2 < farT)  farT  = t2;
                if (nearT > farT) return false;
            }
            tNear = nearT;
            tFar  = farT;
            return true;
        }
    };
}

#endif
