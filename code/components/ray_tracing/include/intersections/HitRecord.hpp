#pragma once
#ifndef __RT_HIT_RECORD_HPP__
#define __RT_HIT_RECORD_HPP__

// 相交记录（实验三）
// 记录一次光线与几何体相交的结果：距离 t、交点、法线、材质句柄
// 用 std::optional 包装，因此可以表示"没有相交"的情况

#include <optional>

#include "geometry/vec.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    struct HitRecordBase
    {
        float t;            // 交点对应的光线参数（距离）
        Vec3 hitPoint;      // 交点坐标
        Vec3 normal;        // 交点处法线（未归一化也可以，使用前统一归一化）
        Handle material;    // 相交物体的材质
    };

    using HitRecord = optional<HitRecordBase>;

    // 没有相交
    inline
    HitRecord getMissRecord() {
        return nullopt;
    }

    // 构造一条相交记录
    inline
    HitRecord getHitRecord(float t, const Vec3& hitPoint, const Vec3& normal, Handle material) {
        return make_optional<HitRecordBase>(HitRecordBase{t, hitPoint, normal, material});
    }
}

#endif
