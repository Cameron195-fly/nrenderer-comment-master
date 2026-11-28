#pragma once
#ifndef __RT_CAMERA_HPP__
#define __RT_CAMERA_HPP__

// 针孔相机（实验三）
// 负责把像素平面上的归一化坐标 (s, t) 转换成一条从视点出发的主光线。
// 当光圈 aperture > 0 时，还可以在镜头圆盘上随机采样，得到景深效果。

#include <cmath>

#include "scene/Camera.hpp"
#include "geometry/vec.hpp"
#include "Ray.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    class Camera
    {
    private:
        const NRenderer::Camera& camera;    // 场景中配置的相机参数
        Vec3 u, v, w;                       // 相机坐标系基向量
        Vec3 horizontal;                    // 视平面水平方向向量
        Vec3 vertical;                      // 视平面垂直方向向量
        Vec3 lowerLeft;                     // 视平面左下角
        Vec3 position;                      // 视点位置
        float lensRadius;                   // 镜头半径（用于景深）

    public:
        explicit Camera(const NRenderer::Camera& cam)
            : camera                (cam)
        {
            position = camera.position;
            lensRadius = camera.aperture / 2.f;

            // 视场角限制在 [20, 160] 度，防止参数异常
            auto vfov = NRenderer::clamp(camera.fov, 160.f, 20.f);
            auto theta = glm::radians(vfov);
            auto halfHeight = tanf(theta / 2.f);
            auto halfWidth = camera.aspect * halfHeight;

            // 构建相机坐标系，w 指向相机后方
            w = glm::normalize(camera.position - camera.lookAt);
            u = glm::normalize(glm::cross(camera.up, w));
            v = glm::cross(w, u);

            auto focusDis = camera.focusDistance;

            lowerLeft  = position - halfWidth  * focusDis * u
                                  - halfHeight * focusDis * v
                                  - focusDis * w;
            horizontal = 2.f * halfWidth  * focusDis * u;
            vertical   = 2.f * halfHeight * focusDis * v;
        }

        // 发射主光线（小孔成像）
        // s: [0,1] 的水平归一化坐标
        // t: [0,1] 的垂直归一化坐标
        Ray shoot(float s, float t) const {
            return Ray{position, lowerLeft + s * horizontal + t * vertical - position};
        }

        // 发射主光线（带景深：在镜头圆盘上采样 a、b 两个 [0,1] 随机数）
        Ray shoot(float s, float t, float a, float b) const {
            if (lensRadius <= 0.f) return shoot(s, t);
            // 在单位圆盘内均匀采样，再乘上镜头半径
            float angle = 2.f * 3.1415926535898f * a;
            float radius = lensRadius * sqrtf(NRenderer::clamp(b));
            Vec3 offset = radius * (cosf(angle) * u + sinf(angle) * v);
            // 以焦平面上的点为参考，使得焦平面上的点依然清晰
            Vec3 target = lowerLeft + s * horizontal + t * vertical;
            return Ray{position + offset, target - (position + offset)};
        }
    };
}

#endif
