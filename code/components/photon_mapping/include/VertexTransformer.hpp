#pragma once
#ifndef __PM_VERTEX_TRANSFORMER_HPP__
#define __PM_VERTEX_TRANSFORMER_HPP__

// 顶点变换器（实验四）
// 把场景中的物体从"模型局部坐标"变换到"世界坐标"，供光子追踪与相机光线使用。
// 同时把网格（mesh）展开成一个个三角形。

#include "scene/Scene.hpp"

namespace PhotonMapping
{
    using namespace NRenderer;
    using namespace std;

    class VertexTransformer
    {
    public:
        // spScene    : 要被变换的场景
        // expandMesh : 是否把网格展开成三角形
        static void exec(SharedScene spScene, bool expandMesh = true);
    };
}

#endif
