// 光线与几何体的相交测试实现（实验四）
#include "Intersections.hpp"

namespace PhotonMapping::Intersection
{
    // 光线与球体求交
    // 球面上的点满足 |p - c|^2 = r^2，把 p = o + t*d 代入得到关于 t 的二次方程：
    //   (d.d) t^2 + 2 (oc.d) t + (oc.oc - r^2) = 0
    HitRecord xSphere(const Ray& ray, const Sphere& sphere, float tMin, float tMax) {
        const Vec3 oc = ray.origin - sphere.position;
        const float r = sphere.radius;
        const float a = glm::dot(ray.direction, ray.direction);
        if (a <= 0.f) return getMissRecord();
        const float b = glm::dot(oc, ray.direction);
        const float c = glm::dot(oc, oc) - r * r;
        const float discriminant = b * b - a * c;
        if (discriminant <= 0.f) return getMissRecord();
        const float sqrtDiscriminant = sqrtf(discriminant);
        // 先取较近的根
        float t = (-b - sqrtDiscriminant) / a;
        if (t < tMax && t > tMin) {
            const Vec3 hitPoint = ray.at(t);
            return getHitRecord(t, hitPoint, (hitPoint - sphere.position) / r, sphere.material);
        }
        // 再取较远的根
        t = (-b + sqrtDiscriminant) / a;
        if (t < tMax && t > tMin) {
            const Vec3 hitPoint = ray.at(t);
            return getHitRecord(t, hitPoint, (hitPoint - sphere.position) / r, sphere.material);
        }
        return getMissRecord();
    }

    // 光线与三角形求交（Moller-Trumbore 算法，双面求交）
    // 交点可以写成重心坐标 p = v1 + u*(v2-v1) + v*(v3-v1)
    HitRecord xTriangle(const Ray& ray, const Triangle& triangle, float tMin, float tMax) {
        const Vec3& v1 = triangle.v1;
        const Vec3& v2 = triangle.v2;
        const Vec3& v3 = triangle.v3;

        const Vec3 edge1 = v2 - v1;
        const Vec3 edge2 = v3 - v1;
        const Vec3 pvec = glm::cross(ray.direction, edge2);
        const float det = glm::dot(edge1, pvec);

        // 光线与三角形平面平行
        if (fabsf(det) < 1e-8f) return getMissRecord();

        const float invDet = 1.f / det;
        const Vec3 tvec = ray.origin - v1;
        const float u = glm::dot(tvec, pvec) * invDet;
        if (u < 0.f || u > 1.f) return getMissRecord();

        const Vec3 qvec = glm::cross(tvec, edge1);
        const float v = glm::dot(ray.direction, qvec) * invDet;
        if (v < 0.f || u + v > 1.f) return getMissRecord();

        const float t = glm::dot(edge2, qvec) * invDet;
        if (t < tMin || t > tMax) return getMissRecord();

        // 优先使用场景文件中给定的法线，若法线无效则用叉积计算几何法线
        Vec3 normal = triangle.normal;
        if (glm::length(normal) < 1e-8f) {
            normal = glm::cross(edge1, edge2);
        }
        return getHitRecord(t, ray.at(t), glm::normalize(normal), triangle.material);
    }

    // 光线与平面四边形求交
    // 平面方程：N.(p - p0) = 0，代入 p = o + t*d 得 t = (N.p0 - N.o) / (N.d)
    // 再用 u、v 两个基向量判断交点是否落在四边形内
    HitRecord xPlane(const Ray& ray, const Plane& plane, float tMin, float tMax) {
        const Vec3 normal = glm::normalize(plane.normal);

        const float ndotd = glm::dot(normal, ray.direction);
        if (fabsf(ndotd) < 1e-8f) return getMissRecord();

        const float t = (glm::dot(normal, plane.position) - glm::dot(normal, ray.origin)) / ndotd;
        if (t < tMin || t > tMax) return getMissRecord();

        const Vec3 hitPoint = ray.at(t);

        // 把交点变换到平面局部坐标系，检查是否在四边形内
        const Mat3x3 m{plane.u, plane.v, glm::cross(plane.u, plane.v)};
        const float det = glm::determinant(m);
        if (fabsf(det) < 1e-12f) return getMissRecord();
        const Vec3 local = glm::inverse(m) * (hitPoint - plane.position);
        if (local.x < 0.f || local.x > 1.f) return getMissRecord();
        if (local.y < 0.f || local.y > 1.f) return getMissRecord();

        return getHitRecord(t, hitPoint, normal, plane.material);
    }

    // 光线与矩形面光源求交
    // 面光源用 位置 + 两条边向量 (u, v) 描述，朝向为 normalize(cross(u, v))
    HitRecord xAreaLight(const Ray& ray, const AreaLight& light, float tMin, float tMax) {
        const Vec3 normal = glm::normalize(glm::cross(light.u, light.v));

        const float ndotd = glm::dot(normal, ray.direction);
        if (fabsf(ndotd) < 1e-8f) return getMissRecord();

        const float t = (glm::dot(normal, light.position) - glm::dot(normal, ray.origin)) / ndotd;
        if (t < tMin || t > tMax) return getMissRecord();

        const Vec3 hitPoint = ray.at(t);

        const Mat3x3 m{light.u, light.v, glm::cross(light.u, light.v)};
        const float det = glm::determinant(m);
        if (fabsf(det) < 1e-12f) return getMissRecord();
        const Vec3 local = glm::inverse(m) * (hitPoint - light.position);
        if (local.x < 0.f || local.x > 1.f) return getMissRecord();
        if (local.y < 0.f || local.y > 1.f) return getMissRecord();

        // 面光源没有材质句柄
        return getHitRecord(t, hitPoint, normal, Handle{});
    }
}
