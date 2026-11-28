#pragma once
#ifndef __PM_CAMERA_HPP__
#define __PM_CAMERA_HPP__

// 针孔相机（实验四）
// 1. shoot(s, t)：把像素平面上的归一化坐标 (s, t) 转换成一条从视点出发的主光线；
// 2. project(p, s, t)：把世界坐标点投影回像素平面，光子图可视化（光子点云）
//    需要用它把每个光子画到图像上。

#include <cmath>

#include "Ray.hpp"
#include "geometry/vec.hpp"
#include "scene/Camera.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    class Camera
    {
    private:
        Vec3 position;          // 视点位置
        Vec3 u, v, w;           // 相机坐标系基向量（w 指向相机后方）
        Vec3 horizontal;        // 视平面水平方向向量
        Vec3 vertical;          // 视平面垂直方向向量
        Vec3 lowerLeft;         // 视平面左下角
        float halfWidth = 0.f;  // 视平面上距离为 1 时的半宽度（与 aspect 有关）
        float halfHeight = 0.f; // 视平面上距离为 1 时的半高度（与 fov 有关）

    public:
        explicit Camera(const NRenderer::Camera& cam)
            : position        (cam.position)
        {
            // 视场角限制在 [20, 160] 度，防止参数异常
            const auto vfov = NRenderer::clamp(cam.fov, 160.f, 20.f);
            const auto theta = glm::radians(vfov);
            halfHeight = tanf(theta / 2.f);
            halfWidth = cam.aspect * halfHeight;
            const float focusDis = cam.focusDistance > 1e-6f ? cam.focusDistance : 0.1f;

            // 构建相机坐标系
            w = glm::normalize(cam.position - cam.lookAt);
            u = glm::normalize(glm::cross(cam.up, w));
            v = glm::cross(w, u);

            // 视平面放在距离视点 focusDis 的位置
            const float halfWidthFocus  = halfWidth * focusDis;
            const float halfHeightFocus = halfHeight * focusDis;

            lowerLeft  = position - halfWidthFocus * u
                                  - halfHeightFocus * v
                                  - focusDis * w;
            horizontal = 2.f * halfWidthFocus * u;
            vertical   = 2.f * halfHeightFocus * v;
        }

        // 发射主光线：s、t 都是 [0,1] 的归一化坐标（(0,0) 为左下角）
        inline
        Ray shoot(float s, float t) const {
            return Ray{position, lowerLeft + s * horizontal + t * vertical - position};
        }

        // 把世界坐标点投影回像素平面，返回的 s、t 在 [0,1] 之外表示不在视锥内
        inline
        bool project(const Vec3& p, float& s, float& t) const {
            const Vec3 d = p - position;
            // w 指向相机后方，所以点在相机前方时 dot(d, w) 为负
            const float depth = -glm::dot(d, w);
            if (depth <= 1e-6f) return false;
            // 把方向缩放到"到视平面距离为 1"的平面，再用半宽高压回 [0,1]
            const Vec3 dir = d / depth;
            s = 0.5f + glm::dot(dir, u) / (2.f * halfWidth);
            t = 0.5f + glm::dot(dir, v) / (2.f * halfHeight);
            return true;
        }
    };
}

#endif
