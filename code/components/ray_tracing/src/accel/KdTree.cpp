// KD-Tree 加速结构的构建与遍历实现（实验三）
#include "accel/KdTree.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "intersections/intersections.hpp"

namespace RayTracing
{
    // 几何体求交的分发函数
    static HitRecord intersectPrimitive(const Scene& scene, const Primitive& prim,
                                        const Ray& ray, float tMin, float tMax) {
        if (prim.type == PrimType::SPHERE) {
            if (prim.index < 0 || (size_t)prim.index >= scene.sphereBuffer.size()) return getMissRecord();
            return Intersection::xSphere(ray, scene.sphereBuffer[prim.index], tMin, tMax);
        }
        if (prim.index < 0 || (size_t)prim.index >= scene.triangleBuffer.size()) return getMissRecord();
        return Intersection::xTriangle(ray, scene.triangleBuffer[prim.index], tMin, tMax);
    }

    // ------------------------------- 构建阶段 -------------------------------
    void KdTree::build(const vector<Primitive>& primList, int leafSize_, int maxDepth_, bool useSAH_) {
        clear();

        primitives = primList;
        leafSize = leafSize_ < 1 ? 1 : leafSize_;
        maxDepth = maxDepth_ < 1 ? 1 : maxDepth_;
        useSAH = useSAH_;

        if (primitives.empty()) return;

        // 整个场景的包围盒作为根节点的区域
        Aabb rootBox;
        for (const auto& p : primitives) rootBox.expand(p.box);
        if (!rootBox.valid()) return;

        // 物体索引数组，构建过程中会被原地划分
        vector<int> ids(primitives.size());
        for (size_t i = 0; i < ids.size(); i++) ids[i] = (int)i;

        nodes.reserve(primitives.size() * 2);

        auto startTime = std::chrono::steady_clock::now();
        buildNode(ids, 0, (int)ids.size(), rootBox, 0);
        auto endTime = std::chrono::steady_clock::now();
        buildTimeMs = std::chrono::duration<double, std::milli>(endTime - startTime).count();
    }

    int KdTree::buildNode(vector<int>& ids, int begin, int count, const Aabb& region, int depth) {
        const int nodeIndex = (int)nodes.size();
        nodes.push_back(Node{});
        nodes[nodeIndex].box = region;
        if (depth > maxDepthReached) maxDepthReached = depth;

        // 叶节点条件：物体数足够少，或者达到最大深度
        if (count <= leafSize || depth >= maxDepth) {
            makeLeaf(nodeIndex, ids, begin, count);
            return nodeIndex;
        }

        // 选择划分轴：包围盒最长的轴（轮换 X/Y/Z 的自适应版本）
        const int axis = region.longestAxis();

        // 选择划分位置：中位数划分或 SAH 代价函数划分
        float splitPos = 0.f;
        if (useSAH) {
            float bestCost = RT_INFINITY;
            splitPos = chooseSplitBySAH(axis, bestCost, ids, begin, count);
        }
        else {
            splitPos = chooseSplitMedian(axis, ids, begin, count);
        }

        // 三路划分：完全在左侧的、跨越平面的、完全在右侧的
        int leftEnd = begin;
        int rightBegin = begin + count;
        vector<int> across;
        int i = begin;
        while (i < rightBegin) {
            const Primitive& p = primitives[ids[i]];
            if (p.box.maxPoint[axis] <= splitPos) {
                std::swap(ids[i], ids[leftEnd]);
                leftEnd++;
                i++;
            }
            else if (p.box.minPoint[axis] >= splitPos) {
                rightBegin--;
                std::swap(ids[i], ids[rightBegin]);
            }
            else {
                across.push_back(ids[i]);
                i++;
            }
        }

        const int leftCount = leftEnd - begin;
        const int rightCount = begin + count - rightBegin;

        // 无法继续划分（所有物体都跨越分割平面）：退化为叶节点
        if (leftCount == 0 && rightCount == 0) {
            makeLeaf(nodeIndex, ids, begin, count);
            return nodeIndex;
        }

        nodes[nodeIndex].axis = axis;
        nodes[nodeIndex].split = splitPos;

        // 跨越分割平面的物体保存在当前节点自身，保证不会漏检
        nodes[nodeIndex].indexStart = (int)indexList.size();
        for (size_t k = 0; k < across.size(); k++) indexList.push_back(across[k]);
        nodes[nodeIndex].indexCount = (int)across.size();

        // 递归构建左右子树
        if (leftCount > 0) {
            Aabb leftRegion = region;
            leftRegion.maxPoint[axis] = splitPos;
            const int child = buildNode(ids, begin, leftCount, leftRegion, depth + 1);
            nodes[nodeIndex].left = child;
        }
        if (rightCount > 0) {
            Aabb rightRegion = region;
            rightRegion.minPoint[axis] = splitPos;
            const int child = buildNode(ids, rightBegin, rightCount, rightRegion, depth + 1);
            nodes[nodeIndex].right = child;
        }
        return nodeIndex;
    }

    void KdTree::makeLeaf(int nodeIndex, const vector<int>& ids, int begin, int count) {
        nodes[nodeIndex].axis = -1;
        nodes[nodeIndex].indexStart = (int)indexList.size();
        nodes[nodeIndex].indexCount = count;
        for (int i = begin; i < begin + count; i++) indexList.push_back(ids[i]);
        leafNum++;
    }

    // 中位数划分：取物体中心坐标的中位数，保证左右物体数量接近
    float KdTree::chooseSplitMedian(int axis, const vector<int>& ids, int begin, int count) {
        vector<float> centroids(count);
        for (int i = 0; i < count; i++) {
            centroids[i] = primitives[ids[begin + i]].centroid[axis];
        }
        auto mid = centroids.begin() + count / 2;
        std::nth_element(centroids.begin(), mid, centroids.end());
        return *mid;
    }

    // SAH 划分：按物体中心排序后，用"表面积 × 物体数"作为代价挑选最优划分位置
    float KdTree::chooseSplitBySAH(int axis, float& bestCost, const vector<int>& ids, int begin, int count) {
        vector<int> sorted(ids.begin() + begin, ids.begin() + begin + count);
        std::sort(sorted.begin(), sorted.end(), [this, axis](int a, int b) {
            return primitives[a].centroid[axis] < primitives[b].centroid[axis];
        });

        vector<Aabb> prefix(count);
        Aabb box;
        for (int i = 0; i < count; i++) {
            box.expand(primitives[sorted[i]].box);
            prefix[i] = box;
        }
        vector<Aabb> suffix(count);
        box = Aabb{};
        for (int i = count - 1; i >= 0; i--) {
            box.expand(primitives[sorted[i]].box);
            suffix[i] = box;
        }

        float best = RT_INFINITY;
        float bestPos = primitives[sorted[count / 2]].centroid[axis];
        for (int i = 0; i + 1 < count; i++) {
            const float cost = prefix[i].surfaceArea() * float(i + 1)
                             + suffix[i + 1].surfaceArea() * float(count - i - 1);
            if (cost < best) {
                best = cost;
                bestPos = 0.5f * (primitives[sorted[i]].centroid[axis]
                                + primitives[sorted[i + 1]].centroid[axis]);
            }
        }
        bestCost = best;
        return bestPos;
    }

    // ------------------------------- 查询阶段 -------------------------------
    void KdTree::intersect(const Ray& ray, const Scene& scene, float tMin, float tMax,
                           HitRecord& best, float& bestT, RenderStats& stats) const {
        if (nodes.empty()) return;
        intersectNode(0, ray, scene, tMin, tMax, best, bestT, stats);
    }

    void KdTree::intersectNode(int nodeIndex, const Ray& ray, const Scene& scene, float tMin, float tMax,
                               HitRecord& best, float& bestT, RenderStats& stats) const {
        const Node& node = nodes[nodeIndex];

        // 1. 光线与节点包围盒求交：不相交就剪枝
        stats.nodeVisits++;
        stats.boxTests++;
        float tNear = 0.f, tFar = 0.f;
        if (!node.box.intersect(ray, tMin, tMax, tNear, tFar)) return;

        // 2. 叶节点：在叶节点内执行光线-物体求交
        if (node.axis < 0) {
            for (int i = 0; i < node.indexCount; i++) {
                const Primitive& prim = primitives[indexList[node.indexStart + i]];
                stats.primTests++;
                auto record = intersectPrimitive(scene, prim, ray, tMin, bestT);
                if (record && record->t < bestT) {
                    bestT = record->t;
                    best = record;
                }
            }
            return;
        }

        // 3. 内部节点：先访问近端子节点，必要时再访问远端子节点
        const int axis = node.axis;
        const float originAxis = ray.origin[axis];
        const float dirAxis = ray.direction[axis];

        // 光线与分割平面平行：两个子节点都需要访问，否则会漏掉物体
        if (fabsf(dirAxis) < 1e-8f) {
            if (node.left >= 0)  intersectNode(node.left, ray, scene, tMin, tMax, best, bestT, stats);
            for (int i = 0; i < node.indexCount; i++) {
                const Primitive& prim = primitives[indexList[node.indexStart + i]];
                stats.primTests++;
                auto record = intersectPrimitive(scene, prim, ray, tMin, bestT);
                if (record && record->t < bestT) {
                    bestT = record->t;
                    best = record;
                }
            }
            if (node.right >= 0) intersectNode(node.right, ray, scene, tMin, tMax, best, bestT, stats);
            return;
        }

        // 光线与分割平面的交点参数
        const float tSplit = (node.split - originAxis) / dirAxis;
        const int nearChild = (dirAxis > 0.f) ? node.left  : node.right;
        const int farChild  = (dirAxis > 0.f) ? node.right : node.left;

        // 近端
        if (nearChild >= 0) {
            intersectNode(nearChild, ray, scene, tMin, (tSplit < tMax ? tSplit : tMax), best, bestT, stats);
        }

        // 跨越分割平面的物体：必须测试一次
        for (int i = 0; i < node.indexCount; i++) {
            const Primitive& prim = primitives[indexList[node.indexStart + i]];
            stats.primTests++;
            auto record = intersectPrimitive(scene, prim, ray, tMin, bestT);
            if (record && record->t < bestT) {
                bestT = record->t;
                best = record;
            }
        }

        // 远端：只有在近端没有找到更近的交点时才有必要进入
        if (farChild >= 0 && bestT > tSplit) {
            intersectNode(farChild, ray, scene, (tSplit > tMin ? tSplit : tMin), bestT, best, bestT, stats);
        }
    }
}
