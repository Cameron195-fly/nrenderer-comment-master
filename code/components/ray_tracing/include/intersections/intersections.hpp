#pragma once
#ifndef __RT_INTERSECTIONS_HPP__
#define __RT_INTERSECTIONS_HPP__

// 光线与几何体的相交测试（实验三）
//  - 球体：解析二次方程求根
//  - 三角形：Moller-Trumbore 重心坐标法
//  - 平面：平面方程求参数 t，再判断交点是否落在四边形区域内
// 另外提供几何体包围盒的求解函数，供 KD-Tree 构建使用

#include "HitRecord.hpp"
#include "Ray.hpp"
#include "accel/Aabb.hpp"
#include "scene/Scene.hpp"

namespace RayTracing
{
    // 面积光的命中结果（大作业 A1 · M4）
    //
    // 为什么需要它：M1–M3 里面积光只存在于"光源采样"这条路径上，它本身不是可求交的几何体，
    // 于是 BSDF 采样出来的光线会"穿过"灯打到天花板 —— 镜面球里看不到亮着的灯，
    // 也没法做 BSDF 侧与光源侧的多重重要性采样（MIS）。
    // M4 把面积光变成可命中几何体，命中时返回它的辐亮度，供 MIS 组合。
    struct AreaLightHit
    {
        bool  hit    = false;
        float t      = RT_INFINITY;
        Vec3  point  = {};
        Vec3  normal = {};     // 发光面法线（指向发光方向，单位向量）
        float area   = 0.f;    // 矩形面积，MIS 里算 pdf 要用
    };

    namespace Intersection
    {
        // 光线与球体求交
        HitRecord xSphere(const Ray& ray, const Sphere& sphere, float tMin = 0.f, float tMax = RT_INFINITY);

        // 光线与三角形求交（双面，不剔除背面）
        HitRecord xTriangle(const Ray& ray, const Triangle& triangle, float tMin = 0.f, float tMax = RT_INFINITY);

        // 光线与平面四边形求交
        HitRecord xPlane(const Ray& ray, const Plane& plane, float tMin = 0.f, float tMax = RT_INFINITY);

        // 求球体的轴对齐包围盒
        Aabb sphereBounds(const Sphere& sphere);

        // 求三角形的轴对齐包围盒
        Aabb triangleBounds(const Triangle& triangle);

        // 光线与矩形面积光求交（大作业 A1 · M4）
        // 单面发光：只有从发光面一侧射来的光线才算命中（dot(ray.direction, normal) < 0），
        // 否则从背面上方看灯应该什么也看不到，与 M1 里 cosLight > 0 的判定保持一致。
        AreaLightHit xAreaLight(const Ray& ray, const AreaLight& light,
                                float tMin = 0.f, float tMax = RT_INFINITY);
    }
}

#endif
