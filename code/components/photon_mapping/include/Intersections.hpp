#pragma once
#ifndef __PM_INTERSECTIONS_HPP__
#define __PM_INTERSECTIONS_HPP__

// 光线与几何体的相交测试（实验四）
//   - 球体：解析二次方程求根
//   - 三角形：Moller-Trumbore 重心坐标法
//   - 平面四边形：平面方程求参数 t，再判断交点是否落在四边形区域内
//   - 面光源：与平面四边形同样的做法（面光源是一个矩形）
//
// 光子追踪（建图阶段）与相机光线（渲染阶段）使用同一套求交函数。

#include "HitRecord.hpp"
#include "Ray.hpp"
#include "scene/Scene.hpp"

namespace PhotonMapping
{
    namespace Intersection
    {
        // 光线与球体求交
        HitRecord xSphere(const Ray& ray, const Sphere& sphere, float tMin = 0.f, float tMax = PM_INFINITY);

        // 光线与三角形求交（双面，不剔除背面）
        HitRecord xTriangle(const Ray& ray, const Triangle& triangle, float tMin = 0.f, float tMax = PM_INFINITY);

        // 光线与平面四边形求交
        HitRecord xPlane(const Ray& ray, const Plane& plane, float tMin = 0.f, float tMax = PM_INFINITY);

        // 光线与矩形面光源求交（返回的法线就是面光源的朝向）
        HitRecord xAreaLight(const Ray& ray, const AreaLight& light, float tMin = 0.f, float tMax = PM_INFINITY);
    }
}

#endif
