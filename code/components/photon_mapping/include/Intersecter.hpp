#pragma once
#ifndef __PM_INTERSECTER_HPP__
#define __PM_INTERSECTER_HPP__

// 场景求交器（实验四）
// 光子追踪与相机光线都用它求最近交点。
// 康奈尔盒场景只有十几个几何体，直接遍历所有几何体即可（不需要加速结构）。

#include "HitRecord.hpp"
#include "Intersections.hpp"
#include "Ray.hpp"
#include "scene/Scene.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    class SceneIntersecter
    {
    private:
        const Scene& scene;

    public:
        explicit SceneIntersecter(const Scene& scene)
            : scene(scene)
        {}

        // 求最近交点
        HitRecord closestHit(const Ray& ray, float tMin = PM_EPSILON, float tMax = PM_INFINITY) const {
            HitRecord closest = getMissRecord();
            float bestT = tMax;

            // 平面是无限大的四边形，先遍历
            for (const auto& plane : scene.planeBuffer) {
                auto record = Intersection::xPlane(ray, plane, tMin, bestT);
                if (record && record->t < bestT) {
                    bestT = record->t;
                    closest = record;
                }
            }
            // 球体
            for (const auto& sphere : scene.sphereBuffer) {
                if (sphere.radius <= 0.f) continue;
                auto record = Intersection::xSphere(ray, sphere, tMin, bestT);
                if (record && record->t < bestT) {
                    bestT = record->t;
                    closest = record;
                }
            }
            // 三角形
            for (const auto& triangle : scene.triangleBuffer) {
                auto record = Intersection::xTriangle(ray, triangle, tMin, bestT);
                if (record && record->t < bestT) {
                    bestT = record->t;
                    closest = record;
                }
            }
            return closest;
        }

        // 遮挡测试：在 [tMax] 以内是否被任何几何体遮挡（阴影光线用）
        // 只需要知道"有没有挡住"，所以命中一个就可以立刻返回，不必求最近交点
        bool occluded(const Ray& ray, float tMax = PM_INFINITY) const {
            for (const auto& plane : scene.planeBuffer) {
                if (Intersection::xPlane(ray, plane, PM_EPSILON, tMax)) return true;
            }
            for (const auto& sphere : scene.sphereBuffer) {
                if (sphere.radius <= 0.f) continue;
                if (Intersection::xSphere(ray, sphere, PM_EPSILON, tMax)) return true;
            }
            for (const auto& triangle : scene.triangleBuffer) {
                if (Intersection::xTriangle(ray, triangle, PM_EPSILON, tMax)) return true;
            }
            return false;
        }
    };
}

#endif
