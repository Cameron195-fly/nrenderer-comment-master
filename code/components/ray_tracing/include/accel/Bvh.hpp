#pragma once
#ifndef __RT_BVH_HPP__
#define __RT_BVH_HPP__

// BVH 加速结构（大作业 A1 · M5）
//
// 与已有 KD-Tree（实验三）的区别：
//   KD-Tree：拿**轴对齐平面**切**空间**，跨越平面的三角形会被"寄放"在内部节点里，
//            光线每穿过一层都要把这些跨越物体再测一遍；
//   BVH   ：只切**物体集合**，每个三角形恰好属于一个叶节点、不会被重复测试；
//            代价是兄弟节点的包围盒允许重叠（但通常重叠很小）。
//
// 划分质量用 **SAH（Surface Area Heuristic）** 决定：
//
//     cost = C_trav + (A_L / A_p) · N_L + (A_R / A_p) · N_R
//
// 即"光线同时命中某个子的概率"正比于它的表面积，而命中后要测 N 个图元。
// 实现用**分桶 SAH**：每个轴把质心范围切成 BVH_BINS 个桶，
// 一次线性扫描统计每个桶的包围盒与计数，再前缀/后缀扫描求每个候选切分的代价，
// 复杂度 O(n log n)，比"排序后逐个位置试"（同样是 O(n log n) 但常数大得多）快。
//
// 构建与遍历：
//   - 构建：递归对半划分物体数组（原地 partition），节点放进平坦数组；
//   - 遍历：显式栈 + 近端优先（先压远端、再压近端），支持按 bestT 提前剪枝。

#include <vector>

#include "Ray.hpp"
#include "Stats.hpp"
#include "accel/Aabb.hpp"
#include "accel/Primitive.hpp"
#include "intersections/HitRecord.hpp"
#include "scene/Scene.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    // 分桶数：12 是文献里的常用取值（再大收益递减、构建变慢）
    constexpr int BVH_BINS = 12;

    class Bvh
    {
    public:
        // 节点：box 覆盖该子树所有图元；count > 0 表示叶节点
        struct Node
        {
            Aabb box;               // 该节点的包围盒
            int  left  = -1;        // 左孩子（内部节点）
            int  right = -1;        // 右孩子（内部节点）
            int  first = 0;         // 叶节点：order[] 里的起始下标
            int  count = 0;         // 叶节点：图元个数（>0 即叶节点）
            int  axis  = -1;        // 内部节点：划分轴（近端优先遍历用）
        };

    private:
        vector<Node>      nodes;       // 所有节点（平坦数组）
        vector<int>       order;       // 图元索引：构建时原地划分，叶节点连续存放
        vector<Primitive> primitives;  // 图元副本（与 order 的下标空间一致）
        size_t leafNum = 0;            // 叶节点个数
        int    maxDepthReached = 0;    // 实际达到的最大深度
        double buildTimeMs = 0.0;      // 构建耗时
        int    leafSize  = 4;          // 叶节点图元数阈值
        int    maxDepth  = 48;         // 最大递归深度（保险丝）

        int  buildNode(int begin, int end, int depth);
        void makeLeaf(int nodeIndex, int begin, int end);

    public:
        Bvh() = default;

        // 构建 BVH
        // primList：参与加速的图元列表
        // leafSize_：叶节点图元数阈值
        // maxDepth_：最大递归深度（默认 48，正常数据远达不到）
        void build(const vector<Primitive>& primList, int leafSize_ = 4, int maxDepth_ = 48);

        // 清空
        void clear() {
            nodes.clear();
            order.clear();
            primitives.clear();
            leafNum = 0;
            maxDepthReached = 0;
            buildTimeMs = 0.0;
        }

        inline bool empty() const { return nodes.empty(); }

        inline size_t getNodeNum()   const { return nodes.size(); }
        inline size_t getLeafNum()   const { return leafNum; }
        inline int    getMaxDepth()  const { return maxDepthReached; }
        inline double getBuildTime() const { return buildTimeMs; }

        // 遍历求最近交点（与 KdTree::intersect 同签名，便于 RayTracer 切换）
        void intersect(const Ray& ray, const Scene& scene, float tMin, float tMax,
                       HitRecord& best, float& bestT, RenderStats& stats) const;
    };
}

#endif
