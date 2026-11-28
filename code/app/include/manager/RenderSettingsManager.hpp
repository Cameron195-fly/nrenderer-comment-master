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