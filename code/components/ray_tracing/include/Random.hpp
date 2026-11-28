#pragma once
#ifndef __RT_RANDOM_HPP__
#define __RT_RANDOM_HPP__

// 随机数发生器（实验三）
// 用于像素内部抖动采样（抗锯齿）以及镜头圆盘采样。
// 每个渲染线程使用独立的实例，避免线程间竞争。

#include <random>

namespace RayTracing
{
    class Random
    {
    private:
        std::mt19937 engine;
        std::uniform_real_distribution<float> dist;

    public:
        explicit Random(unsigned int seed = 20240517u)
            : engine                (seed)
            , dist                  (0.f, 1.f)
        {}

        // 返回 [0,1) 之间的随机数
        float next() {
            return dist(engine);
        }
    };
}

#endif
