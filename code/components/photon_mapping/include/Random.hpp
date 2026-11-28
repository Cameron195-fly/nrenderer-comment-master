#pragma once
#ifndef __PM_RANDOM_HPP__
#define __PM_RANDOM_HPP__

// 随机数发生器（实验四）
// 光子发射、俄罗斯轮盘赌、半球采样、像素抖动采样都需要随机数。
// 每个线程持有独立的实例（给定不同种子），因此建图过程天然并行，
// 而且同一个种子可以得到可重复的结果，便于对比不同光子数目下的统计量。

#include <random>

namespace PhotonMapping
{
    class Random
    {
    private:
        std::mt19937 engine;
        std::uniform_real_distribution<float> dist;

    public:
        explicit Random(unsigned int seed = 20241120u)
            : engine                (seed)
            , dist                  (0.f, 1.f)
        {}

        // [0, 1) 之间的随机数
        inline
        float next() {
            return dist(engine);
        }

        // [minV, maxV) 之间的随机数
        inline
        float next(float minV, float maxV) {
            return minV + (maxV - minV) * next();
        }
    };
}

#endif
