#pragma once
#ifndef __RT_ACCEL_PRIMITIVE_HPP__
#define __RT_ACCEL_PRIMITIVE_HPP__

// 参与加速结构的几何体引用（实验三提炼；M5 由 KdTree.hpp 抽出，供 KD-Tree 与 BVH 共用）
//
// 平面是无限大的，无法放进包围盒层次，所以不在 Primitive 里 —— 由 RayTracer
// 在每次求交时单独遍历（场景里平面通常只有 5 个）。

#include "Ray.hpp"
#include "Stats.hpp"
#include "accel/Aabb.hpp"
#include "intersections/HitRecord.hpp"
#include "intersections/intersections.hpp"
#include "scene/Scene.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    enum class PrimType
    {
        SPHERE = 0,
        TRIANGLE = 1
    };

    // 几何体引用：类型 + 在场景缓冲区中的下标 + 包围盒 + 中心
    struct Primitive
    {
        PrimType type = PrimType::TRIANGLE;
        int index = 0;
        Aabb box;
        Vec3 centroid = {0.f, 0.f, 0.f};
    };

    // 几何体求交的分发函数（KD-Tree 与 BVH 共用）
    inline HitRecord intersectPrimitive(const Scene& scene, const Primitive& prim,
                                        const Ray& ray, float tMin, float tMax) {
        if (prim.type == PrimType::SPHERE) {
            if (prim.index < 0 || (size_t)prim.index >= scene.sphereBuffer.size()) return getMissRecord();
            return Intersection::xSphere(ray, scene.sphereBuffer[prim.index], tMin, tMax);
        }
        if (prim.index < 0 || (size_t)prim.index >= scene.triangleBuffer.size()) return getMissRecord();
        return Intersection::xTriangle(ray, scene.triangleBuffer[prim.index], tMin, tMax);
    }
}

#endif
