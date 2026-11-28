#pragma once
#ifndef __RT_KD_TREE_HPP__
#define __RT_KD_TREE_HPP__

// KD-Tree 加速结构（实验三）
//
// 构建阶段：
//   1. 从整个场景的包围盒开始；
//   2. 选择划分轴（取包围盒最长的轴，等价于轮换 X/Y/Z 的一种自适应版本）；
//   3. 按物体中心的中位数划分（也提供 SAH 代价函数划分，可自行开启）；
//   4. 跨越划分平面的物体会被保存在当前节点自身，保证不会漏检；
//   5. 递归处理左右子节点，直到叶节点物体数小于阈值。
//
// 查询阶段：
//   1. 光线与节点包围盒求交，不相交直接剪枝（跳过）；
//   2. 若是叶节点，在叶节点内做光线-物体求交，保留最近交点；
//   3. 否则先进入靠近射线起点的子节点，若在分割平面之前还没找到交点，
//      再进入远端子节点；节点自身保存的跨越物体也要测试一次。

#include <utility>
#include <vector>

#include "Ray.hpp"
#include "Stats.hpp"
#include "accel/Aabb.hpp"
#include "intersections/HitRecord.hpp"
#include "scene/Scene.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    // 参与加速的几何体类型（平面是无限大的，无法放入 KD-Tree，单独遍历）
    enum class PrimType
    {
        SPHERE = 0,
        TRIANGLE = 1
    };

    // 几何体引用：类型 + 在场景缓冲区中的下标 + 包围盒 + 中心
    struct Primitive
    {
        PrimType type = PrimType::TRIANGLE;
        int index = 0;
        Aabb box;
        Vec3 centroid = {0.f, 0.f, 0.f};
    };

    class KdTree
    {
    public:
        // 节点：包围盒 + 划分信息 + 左右孩子 + 物体索引列表
        struct Node
        {
            Aabb box;               // 该节点负责的空间区域
            int axis = -1;          // 划分轴，-1 表示叶节点
            float split = 0.f;      // 划分平面位置
            int left = -1;          // 左孩子下标
            int right = -1;         // 右孩子下标
            int indexStart = 0;     // 物体索引列表的起始位置
            int indexCount = 0;     // 物体索引个数
        };

    private:
        vector<Node> nodes;             // 所有节点
        vector<int> indexList;          // 物体索引存储池（叶节点物体 + 跨越平面的物体）
        vector<Primitive> primitives;   // 参与加速的几何体
        size_t leafNum = 0;             // 叶节点个数
        int maxDepthReached = 0;        // 实际达到的最大深度
        double buildTimeMs = 0.0;       // 构建耗时
        int leafSize = 4;               // 叶节点最大物体数阈值
        int maxDepth = 32;              // 最大递归深度
        bool useSAH = false;            // 是否使用 SAH 划分

    public:
        KdTree() = default;

        // 构建 KD-Tree
        // primList: 参与加速的几何体列表
        // leafSize_: 叶节点物体数阈值
        // maxDepth_: 最大递归深度
        // useSAH_: 是否使用 SAH 划分（默认使用中位数划分）
        void build(const vector<Primitive>& primList, int leafSize_ = 4, int maxDepth_ = 32, bool useSAH_ = false);

        // 清空
        void clear() {
            nodes.clear();
            indexList.clear();
            primitives.clear();
            leafNum = 0;
            maxDepthReached = 0;
            buildTimeMs = 0.0;
        }

        inline bool empty() const {
            return nodes.empty();
        }

        inline size_t getNodeNum()   const { return nodes.size(); }
        inline size_t getLeafNum()   const { return leafNum; }
        inline int    getMaxDepth()  const { return maxDepthReached; }
        inline double getBuildTime() const { return buildTimeMs; }

        // 遍历：求最近交点
        // best / bestT 为输入输出参数（可以和已有的交点比较，取更近的）
        void intersect(const Ray& ray, const Scene& scene, float tMin, float tMax,
                       HitRecord& best, float& bestT, RenderStats& stats) const;

    private:
        int buildNode(vector<int>& ids, int begin, int count, const Aabb& region, int depth);
        void makeLeaf(int nodeIndex, const vector<int>& ids, int begin, int count);
        float chooseSplitMedian(int axis, const vector<int>& ids, int begin, int count);
        float chooseSplitBySAH(int axis, float& bestCost, const vector<int>& ids, int begin, int count);
        void intersectNode(int nodeIndex, const Ray& ray, const Scene& scene, float tMin, float tMax,
                           HitRecord& best, float& bestT, RenderStats& stats) const;
    };
}

#endif
