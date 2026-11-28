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
    }
}

#endif
