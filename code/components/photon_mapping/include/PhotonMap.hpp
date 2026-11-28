#pragma once
#ifndef __PM_PHOTON_MAP_HPP__
#define __PM_PHOTON_MAP_HPP__

// 光子图（实验四核心数据结构）
//
// 对应 PPT 第 7 页："光子图存储在一个平衡的 KD 树中"。
//  - 建树：每次选包围盒最长的那一维作为划分轴，取该维中位数作为划分平面，
//    把光子分成左右两半递归建树，因此树是平衡的，深度约为 log2(N)，
//    在 N 个光子的树中定位 M 个光子的时间复杂度为 O(M log2 N)。
//  - 查询：以查询点为中心向外搜索，用一个大小为 k 的最大堆维护当前找到的
//    最近的 k 个光子；当某个子树的包围盒到查询点的距离大于"当前第 k 近光子"
//    的距离时，该子树整体被剪枝。
//
// 这与 PPT 第 11 页的"以交点 x 为中心构建球体，使其膨胀到恰好包含 N 个光子，
// 此时球体半径记为 r"一一对应：搜索结束后堆中第 k 近光子的距离就是 r。

#include <vector>

#include "geometry/vec.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    // 一个光子：位置 + 表面法线 + 通量
    struct Photon
    {
        Vec3 position;          // 击中表面的位置
        Vec3 normal;            // 表面法线（已翻转到光子入射的一侧）
        Vec3 flux;              // 光子携带的通量 Phi_p（RGB 三通道）
        int  bounce = 0;        // 第几次弹射（0 = 光源直接照到的面）
    };

    class PhotonMap
    {
    public:
        // KD 树节点：内部节点记录划分轴与划分平面，叶节点记录光子区间
        struct Node
        {
            Vec3 minBound;      // 节点包围盒
            Vec3 maxBound;
            int left = -1;      // 左孩子下标（内部节点）
            int right = -1;     // 右孩子下标（内部节点）
            int begin = 0;      // 叶节点：光子下标区间 [begin, end)
            int end = 0;
            float split = 0.f;  // 内部节点：划分平面坐标
            unsigned char axis = 0;  // 内部节点：划分轴（0=x, 1=y, 2=z）
            bool leaf = true;
            int depth = 0;      // 节点深度（仅用于统计）
        };

    private:
        vector<Photon> photons; // 光子数组（建树过程中被重排，叶节点区间连续）
        vector<Node> nodes;     // 节点数组（下标 0 为根）
        int leafSize = 8;       // 叶节点最多容纳的光子数
        int maxDepth = 0;       // 树的最大深度
        int leafCount = 0;      // 叶节点个数
        double buildTimeMs = 0.0;  // 建树耗时

    public:
        PhotonMap() = default;

        // 建立平衡 KD 树（传入的光子数组会被接管并按划分顺序重排）
        void build(vector<Photon>&& photonList, int leafSize = 8);

        // 清空
        void clear();

        inline size_t size() const { return photons.size(); }
        inline bool empty() const { return photons.empty(); }
        const vector<Photon>& getPhotons() const { return photons; }

        // 统计信息
        inline int getNodeNum() const { return (int)nodes.size(); }
        inline int getLeafNum() const { return leafCount; }
        inline int getMaxDepth() const { return maxDepth; }
        inline double getBuildTime() const { return buildTimeMs; }

        // 查询离 p 最近的 k 个光子（只统计 bounce >= minBounce 的光子）
        // 返回这些光子的通量之和；maxDist2 输出第 k 近光子距离的平方（即 r^2）；
        // found 输出实际找到的可用光子数。
        RGB queryFlux(const Vec3& p, int k, int minBounce, float& maxDist2, size_t& found) const;

    private:
        // 递归建树，返回新建节点的下标
        int buildRecursive(int begin, int end, int depth);

        // 计算 [begin, end) 区间内光子的包围盒
        void computeBounds(int begin, int end, Vec3& minBound, Vec3& maxBound) const;

        // 递归查询（heap 是一个按距离维护的最大堆，堆顶为当前第 k 近的光子）
        void queryRecursive(int nodeIndex, const Vec3& p, int k, int minBounce, vector<pair<float, int>>& heap) const;

        // 点到包围盒的最小距离平方（用于剪枝）
        static float distanceToBox2(const Vec3& p, const Vec3& minBound, const Vec3& maxBound);
    };
}

#endif
