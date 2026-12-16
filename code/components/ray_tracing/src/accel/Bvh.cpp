// BVH 加速结构的构建与遍历实现（大作业 A1 · M5）
#include "accel/Bvh.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace RayTracing
{
    // ------------------------------- 构建阶段 -------------------------------
    void Bvh::build(const vector<Primitive>& primList, int leafSize_, int maxDepth_) {
        clear();

        primitives = primList;
        leafSize = leafSize_ < 1 ? 1 : leafSize_;
        maxDepth = maxDepth_ < 1 ? 1 : maxDepth_;

        if (primitives.empty()) return;

        // 图元索引数组：构建时原地划分，叶节点的图元在 order[] 里连续存放
        order.resize(primitives.size());
        for (size_t i = 0; i < order.size(); i++) order[i] = (int)i;

        nodes.reserve(primitives.size() * 2);

        auto startTime = std::chrono::steady_clock::now();
        buildNode(0, (int)primitives.size(), 0);
        auto endTime = std::chrono::steady_clock::now();
        buildTimeMs = std::chrono::duration<double, std::milli>(endTime - startTime).count();
    }

    int Bvh::buildNode(int begin, int end, int depth) {
        const int nodeIndex = (int)nodes.size();
        nodes.push_back(Node{});
        if (depth > maxDepthReached) maxDepthReached = depth;

        // ---- 1) 该子树的包围盒 + 质心包围盒 ----
        Aabb box;
        Aabb cbox;
        for (int i = begin; i < end; i++) {
            const Primitive& p = primitives[order[i]];
            box.expand(p.box);
            cbox.expand(p.centroid);
        }
        nodes[nodeIndex].box = box;

        const int n = end - begin;
        if (n <= leafSize || depth >= maxDepth || !box.valid()) {
            makeLeaf(nodeIndex, begin, end);
            return nodeIndex;
        }

        // ---- 2) 分桶 SAH：三个轴各扫一遍，选代价最小的切分 ----
        const float parentArea = box.surfaceArea();
        if (!(parentArea > 0.f)) {           // 退化（所有图元重合）→ 直接成叶
            makeLeaf(nodeIndex, begin, end);
            return nodeIndex;
        }
        const float leafCost = (float)n;      // 不再划分时的代价（叶子里测 n 个图元）

        float bestCost  = RT_INFINITY;
        int   bestAxis  = -1;
        float bestSplit = 0.f;

        for (int axis = 0; axis < 3; axis++) {
            const float cmin = cbox.minPoint[axis];
            const float cmax = cbox.maxPoint[axis];
            const float extent = cmax - cmin;
            if (!(extent > 1e-9f)) continue;  // 这个轴上所有质心重合，没法切

            int  binCount[BVH_BINS] = {0};
            Aabb binBox[BVH_BINS];
            const float inv = (float)BVH_BINS / extent;
            for (int i = begin; i < end; i++) {
                const Primitive& p = primitives[order[i]];
                int b = (int)((p.centroid[axis] - cmin) * inv);
                if (b < 0) b = 0;
                if (b >= BVH_BINS) b = BVH_BINS - 1;
                binCount[b]++;
                binBox[b].expand(p.box);
            }

            // 前缀（左半 0..b）与后缀（右半 b+1..B-1）的包围盒和计数
            Aabb  leftBox[BVH_BINS];
            Aabb  rightBox[BVH_BINS];
            int   leftCnt[BVH_BINS];
            int   rightCnt[BVH_BINS];

            Aabb accBox;
            int  accCnt = 0;
            for (int b = 0; b < BVH_BINS; b++) {
                accBox.expand(binBox[b]);
                accCnt += binCount[b];
                leftBox[b] = accBox;
                leftCnt[b] = accCnt;
            }
            accBox = Aabb{};
            accCnt = 0;
            for (int b = BVH_BINS - 1; b >= 0; b--) {
                accBox.expand(binBox[b]);
                accCnt += binCount[b];
                rightBox[b] = accBox;
                rightCnt[b] = accCnt;
            }

            // 候选切分：把 0..b 放左边、b+1..B-1 放右边
            for (int b = 0; b + 1 < BVH_BINS; b++) {
                if (leftCnt[b] == 0 || rightCnt[b + 1] == 0) continue;
                const float cost = 1.f + (leftBox[b].surfaceArea() * (float)leftCnt[b]
                                        + rightBox[b + 1].surfaceArea() * (float)rightCnt[b + 1])
                                       / parentArea;
                if (cost < bestCost) {
                    bestCost  = cost;
                    bestAxis  = axis;
                    bestSplit = cmin + extent * (float)(b + 1) / (float)BVH_BINS;
                }
            }
        }

        // ---- 3) 划分不划算 / 没有有效切分 → 叶节点 ----
        if (bestAxis < 0 || bestCost >= leafCost) {
            makeLeaf(nodeIndex, begin, end);
            return nodeIndex;
        }

        // ---- 4) 原地划分（按质心与切分位置比较）----
        int mid = begin;
        for (int i = begin; i < end; i++) {
            const int id = order[i];
            if (primitives[id].centroid[bestAxis] < bestSplit) {
                std::swap(order[i], order[mid]);
                mid++;
            }
        }
        if (mid == begin || mid == end) {     // 划分退化（全都落在同一侧）
            makeLeaf(nodeIndex, begin, end);
            return nodeIndex;
        }

        nodes[nodeIndex].axis = bestAxis;

        // 注意：递归会 push_back 到 nodes，可能重新分配，所以这里先记下标、之后再写回
        const int leftChild  = buildNode(begin, mid, depth + 1);
        const int rightChild = buildNode(mid, end, depth + 1);
        nodes[nodeIndex].left  = leftChild;
        nodes[nodeIndex].right = rightChild;
        return nodeIndex;
    }

    void Bvh::makeLeaf(int nodeIndex, int begin, int end) {
        Node& node = nodes[nodeIndex];
        node.left  = -1;
        node.right = -1;
        node.axis  = -1;
        node.first = begin;
        node.count = end - begin;
        leafNum++;
    }

    // ------------------------------- 查询阶段 -------------------------------
    void Bvh::intersect(const Ray& ray, const Scene& scene, float tMin, float tMax,
                        HitRecord& best, float& bestT, RenderStats& stats) const {
        if (nodes.empty()) return;

        // 显式栈（深度上限 48，栈容量 64 足够；保险起见做了上界检查）
        int stack[64];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0) {
            const int nodeIndex = stack[--sp];
            const Node& node = nodes[nodeIndex];

            // 1) 包围盒测试：不相交就整棵子树剪掉
            stats.nodeVisits++;
            stats.boxTests++;
            float tNear = 0.f, tFar = 0.f;
            if (!node.box.intersect(ray, tMin, bestT, tNear, tFar)) continue;

            // 2) 叶节点：逐个图元求交
            if (node.count > 0) {
                for (int i = 0; i < node.count; i++) {
                    const Primitive& prim = primitives[order[node.first + i]];
                    stats.primTests++;
                    auto record = intersectPrimitive(scene, prim, ray, tMin, bestT);
                    if (record && record->t < bestT) {
                        bestT = record->t;
                        best = record;
                    }
                }
                continue;
            }

            // 3) 内部节点：近端优先（先压远端子节点，这样近端先被弹出）
            //    判断依据：子包围盒中心在划分轴上的先后 × 射线方向
            const int   left  = node.left;
            const int   right = node.right;
            if (left < 0 || right < 0) continue;
            if (sp + 2 > 64) continue;        // 栈满（理论上不会发生）

            const int axis = (node.axis >= 0) ? node.axis : node.box.longestAxis();
            const float dir = ray.direction[axis];
            const float cLeft  = nodes[left].box.center()[axis];
            const float cRight = nodes[right].box.center()[axis];
            const bool leftFirst = (dir > 0.f) ? (cLeft <= cRight) : (cLeft >= cRight);

            const int nearChild = leftFirst ? left  : right;
            const int farChild  = leftFirst ? right : left;
            stack[sp++] = farChild;
            stack[sp++] = nearChild;
        }
    }
}
