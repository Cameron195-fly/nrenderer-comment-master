#pragma once
#ifndef __RT_VERTEX_TRANSFORMER_HPP__
#define __RT_VERTEX_TRANSFORMER_HPP__

// 顶点变换器（实验三）
// 把场景中的物体从"模型局部坐标"变换到"世界坐标"，供光线追踪使用。
// 同时把网格（mesh）展开成一个个三角形，这样从 .obj 导入的模型也能参与
// 光线追踪，并且可以被 KD-Tree 加速。

#include "scene/Scene.hpp"

namespace RayTracing
{
    using namespace NRenderer;
    using namespace std;

    class VertexTransformer
    {
    public:
        // spScene : 要被变换的场景
        // expandMesh : 是否把网格展开成三角形
        static void exec(SharedScene spScene, bool expandMesh = true);
    };
}

#endif
