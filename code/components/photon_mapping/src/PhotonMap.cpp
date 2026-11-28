// 光子图（平衡 KD 树）实现（实验四）
#include "PhotonMap.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace PhotonMapping
{
    namespace
    {
        // 每个线程复用一个 k 近邻查询用的缓冲区：
        // 渲染时每像素都要做一次查询，反复 new vector 会明显拖慢速度
        thread_local vector<pair<float, int>> g_queryHeap;
    }

    // 建树：把传入的光子数组接管过来，递归划分成平衡 KD 树
    void PhotonMap::build(vector<Photon>&& photonList, int leafSize_) {
        const auto startTime = chrono::steady_clock::now();

        clear();
        photons = std::move(photonList);
        leafSize = leafSize_ > 0 ? leafSize_ : 8;

        if (!photons.empty()) {
            // 每个光子至少对应一个叶子节点，预留 2N 个节点足够
            nodes.reserve(photons.size() * 2);
            buildRecursive(0, (int)photons.size(), 0);
        }

        const auto endTime = chrono::steady_clock::now();
        buildTimeMs = chrono::duration<double, std::milli>(endTime - startTime).count();
    }

    void PhotonMap::clear() {
        photons.clear();
        photons.shrink_to_fit();
        nodes.clear();
        nodes.shrink_to_fit();
        maxDepth = 0;
        leafCount = 0;
        buildTimeMs = 0.0;
    }

    // 递归建树
    int PhotonMap::buildRecursive(int begin, int end, int depth) {
        const int nodeIndex = (int)nodes.size();
        nodes.push_back(Node{});
        // 注意：后面的递归会继续 push_back，可能让 nodes 重新分配，
        // 因此这里只能通过下标访问，不能持有引用。

        Node& node = nodes[nodeIndex];
        node.begin = begin;
        node.end = end;
        node.depth = depth;
        computeBounds(begin, end, node.minBound, node.maxBound);
        maxDepth = max(maxDepth, depth);

        const int count = end - begin;
        // 光子数不超过叶节点容量 -> 作为叶子节点
        if (count <= leafSize) {
            node.leaf = true;
            leafCount++;
            return nodeIndex;
        }

        // 选包围盒最长的那一维作为划分轴
        const Vec3 extent = node.maxBound - node.minBound;
        int axis = 0;
        if (extent.y > extent.x) axis = 1;
        if (extent.z > extent[axis]) axis = 2;

        // 取该维的中位数作为划分平面，保证树是平衡的
        const int mid = begin + count / 2;
        std::nth_element(photons.begin() + begin,
                         photons.begin() + mid,
                         photons.begin() + end,
                         [axis](const Photon& a, const Photon& b) {
                             return a.position[axis] < b.position[axis];
                         });

        const float split = photons[mid].position[axis];
        const int leftIndex  = buildRecursive(begin, mid, depth + 1);
        const int rightIndex = buildRecursive(mid, end, depth + 1);

        // 递归结束后重新取节点引用（nodes 可能已经重新分配）
        Node& self = nodes[nodeIndex];
        self.leaf  = false;
        self.axis  = (unsigned char)axis;
        self.split = split;
        self.left  = leftIndex;
        self.right = rightIndex;
        return nodeIndex;
    }

    // 计算 [begin, end) 区间内光子的轴对齐包围盒
    void PhotonMap::computeBounds(int begin, int end, Vec3& minBound, Vec3& maxBound) const {
        constexpr float BIG = 3.4e38f;
        minBound = Vec3{BIG, BIG, BIG};
        maxBound = Vec3{-BIG, -BIG, -BIG};
        for (int i = begin; i < end; i++) {
            const Vec3& p = photons[i].position;
            minBound = glm::min(minBound, p);
            maxBound = glm::max(maxBound, p);
        }
    }

    // 点到包围盒的最小距离平方
    float PhotonMap::distanceToBox2(const Vec3& p, const Vec3& minBound, const Vec3& maxBound) {
        float dist2 = 0.f;
        for (int i = 0; i < 3; i++) {
            const float v = p[i];
            if (v < minBound[i]) {
                const float d = minBound[i] - v;
                dist2 += d * d;
            }
            else if (v > maxBound[i]) {
                const float d = v - maxBound[i];
                dist2 += d * d;
            }
        }
        return dist2;
    }

    // 查询离 p 最近的 k 个光子的通量之和
    RGB PhotonMap::queryFlux(const Vec3& p, int k, int minBounce, float& maxDist2, size_t& found) const {
        maxDist2 = 0.f;
        found = 0;
        RGB fluxSum{0.f, 0.f, 0.f};
        if (k <= 0 || photons.empty() || nodes.empty()) return fluxSum;

        // 最大堆：堆顶是当前找到的第 k 近光子（距离最大）
        vector<pair<float, int>>& heap = g_queryHeap;
        heap.clear();
        heap.reserve(k + 1);
        queryRecursive(0, p, k, minBounce, heap);
        if (heap.empty()) return fluxSum;

        maxDist2 = heap.front().first;
        found = heap.size();
        for (const auto& entry : heap) {
            fluxSum += photons[entry.second].flux;
        }
        return fluxSum;
    }

    // 递归查询
    void PhotonMap::queryRecursive(int nodeIndex, const Vec3& p, int k, int minBounce,
                                   vector<pair<float, int>>& heap) const {
        const Node& node = nodes[nodeIndex];

        // 剪枝：若包围盒到查询点的距离都比"当前第 k 近"更远，则整棵子树都不可能有更近的光子
        const float boxDist2 = distanceToBox2(p, node.minBound, node.maxBound);
        if (heap.size() == (size_t)k && boxDist2 > heap.front().first) return;

        if (node.leaf) {
            for (int i = node.begin; i < node.end; i++) {
                const Photon& photon = photons[i];
                // 只统计需要的弹射层级（渲染时通常只用法间接光子的光子）
                if (photon.bounce < minBounce) continue;

                const Vec3 delta = p - photon.position;
                const float dist2 = glm::dot(delta, delta);
                if (heap.size() == (size_t)k && dist2 > heap.front().first) continue;

                // 朝向判断：光子记录时的法线朝向它的入射侧，反射方向在法线的半球内，
                // 所以只有当查询点位于光子法线的一侧时，这个光子才可能照亮查询点。
                if (dist2 > 1e-8f && glm::dot(photon.normal, delta) <= 0.f) continue;

                if (heap.size() < (size_t)k) {
                    heap.push_back({dist2, i});
                    std::push_heap(heap.begin(), heap.end());
                }
                else if (dist2 < heap.front().first) {
                    std::pop_heap(heap.begin(), heap.end());
                    heap.back() = {dist2, i};
                    std::push_heap(heap.begin(), heap.end());
                }
            }
            return;
        }

        // 先访问更靠近查询点的一侧，可以更早收紧剪枝半径
        const float splitValue = p[node.axis];
        int nearChild = node.left;
        int farChild = node.right;
        if (splitValue > node.split) {
            nearChild = node.right;
            farChild = node.left;
        }

        if (nearChild >= 0) queryRecursive(nearChild, p, k, minBounce, heap);

        // 远侧：只有划分平面到查询点的距离不超过当前半径时才需要访问
        if (farChild >= 0) {
            const float d = splitValue - node.split;
            const bool needFar = heap.size() < (size_t)k || d * d <= heap.front().first;
            if (needFar) queryRecursive(farChild, p, k, minBounce, heap);
        }
    }
}
