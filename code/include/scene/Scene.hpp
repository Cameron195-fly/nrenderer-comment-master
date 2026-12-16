#pragma once
#ifndef __NR_SCENE_HPP__
#define __NR_SCENE_HPP__

#include "Texture.hpp"
#include "Material.hpp"
#include "Model.hpp"
#include "Light.hpp"
#include "Camera.hpp"

namespace NRenderer
{
    struct RenderOption
    {
        unsigned int width;
        unsigned int height;
        unsigned int depth;
        unsigned int samplesPerPixel;
        // 实验四：光子映射参数
        unsigned int photonCount;       // 光子数量（10000 ~ 100000）
        unsigned int photonNeighbors;   // 密度估计时使用的近邻光子数 K
        // 大作业 A1 · M1：渲染完成后把结果保存成图片
        bool saveImage = false;         // 是否保存
        string saveFileName;            // 文件名
        string saveDir;                 // 输出目录（空 = 用 NR_RENDER_OUT，再空 = exe 所在目录）
        // 大作业 A1 · M4：积分器选择
        //   0 = DIRECT     直接光采样 + 单次递归（M1–M3 的行为，默认，保证既有证据可复现）
        //   1 = PATHTRACE  路径追踪：NEE + MIS + 俄罗斯轮盘 + 可命中光源
        int integrator = 0;
        // 大作业 A1 · M4：路径追踪的三个技术开关（用来出"关掉某一项"的对照图）
        bool ptNee = true;              // false = 不做 NEE，只靠 BSDF 采样撞上光源
        bool ptMis = true;              // false = 不做 MIS，光源采样权重恒为 1、BSDF 命中光源不计
        bool ptRr  = true;              // false = 不做俄罗斯轮盘，回到深度硬截断
        // 大作业 A1 · M6：色彩管理
        //   toneMap = 0 -> legacy：clamp 到 [0,1] 后 gamma = sqrt（M1–M5 的行为，默认值）
        //   toneMap = 1 -> ACES filmic 色调映射 + sRGB OETF
        int   toneMap  = 0;
        float exposure = 1.f;           // 曝光（线性域，在色调映射之前乘上去）
        bool  saveHdr  = false;         // 额外写一份**线性 HDR**（.pfm，紧跟同一文件名）
        RenderOption()
            : width             (500)
            , height            (500)
            , depth             (4)
            , samplesPerPixel   (16)
            , photonCount       (100000)
            , photonNeighbors   (60)
        {}
    };

    struct Ambient
    {
        enum class Type
        {
            CONSTANT, ENVIROMENT_MAP
        };
        Type type;
        Vec3 constant = {};
        Handle environmentMap = {};
    };

    struct Scene
    {
        Camera camera;

        RenderOption renderOption;

        Ambient ambient;

        // buffers
        vector<Material> materials;
        vector<Texture> textures;

        vector<Model> models;
        vector<Node> nodes;
        // object buffer
        vector<Sphere> sphereBuffer;
        vector<Triangle> triangleBuffer;
        vector<Plane> planeBuffer;
        vector<Mesh> meshBuffer;

        vector<Light> lights;
        // light buffer
        vector<PointLight> pointLightBuffer;
        vector<AreaLight> areaLightBuffer;
        vector<DirectionalLight> directionalLightBuffer;
        vector<SpotLight> spotLightBuffer;
    };
    using SharedScene = shared_ptr<Scene>;
} // namespace NRenderer


#endif