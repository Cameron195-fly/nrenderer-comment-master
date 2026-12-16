#pragma once
#ifndef __NR_RENDER_SETTINGS_MANAGER_HPP__
#define __NR_RENDER_SETTINGS_MANAGER_HPP__

#include "scene/Camera.hpp"

namespace NRenderer
{
    struct RenderSettings
    {
        unsigned int width;
        unsigned int height;
        unsigned int depth;
        unsigned int samplesPerPixel;
        // 实验四：光子映射参数
        unsigned int photonCount;       // 光子数量（10000 ~ 100000）
        unsigned int photonNeighbors;   // 密度估计时使用的近邻光子数 K
        // 大作业 A1 · M1：渲染完成后把结果保存成图片
        bool saveImage = false;
        string saveFileName;
        string saveDir;
        // 大作业 A1 · M4：积分器
        //   0 = DIRECT     直接光采样 + 单次递归（M1–M3 的行为，默认，保证既有证据可复现）
        //   1 = PATHTRACE  路径追踪：NEE + MIS + 俄罗斯轮盘 + 可命中光源
        int integrator = 0;
        // 大作业 A1 · M4：路径追踪的三个技术开关（用来出"关掉某一项"的对照图）
        bool ptNee = true;              // false = 不做 NEE，只靠 BSDF 采样撞上光源
        bool ptMis = true;              // false = 不做 MIS，光源采样权重恒为 1、BSDF 命中光源不计
        bool ptRr  = true;              // false = 不做俄罗斯轮盘，回到深度硬截断
        // 大作业 A1 · M6：色彩管理
        int   toneMap  = 0;             // 0 = legacy clamp+sqrt，1 = ACES filmic + sRGB
        float exposure = 1.f;           // 曝光（线性域）
        bool  saveHdr  = false;         // 额外写一份线性 HDR（.pfm）
        RenderSettings()
            : width             (500)
            , height            (500)
            , depth             (4)
            , samplesPerPixel   (16)
            , photonCount       (100000)
            , photonNeighbors   (60)
        {}
    };
    struct AmbientSettings
    {
        enum Type
        {
            CONSTANT, ENVIROMENT_MAP
        };
        Type type = Type::CONSTANT;
        RGB ambient = {0, 0, 0};
        Handle mapTexture = {};
    };
    struct RenderSettingsManager
    {
        Camera camera = {};
        RenderSettings renderSettings = {};
        AmbientSettings ambientSettings = {};
    };
    
}

#endif