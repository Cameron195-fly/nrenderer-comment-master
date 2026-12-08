#include "server/Server.hpp"
#include "scene/Scene.hpp"
#include "component/RenderComponent.hpp"
#include "Camera.hpp"

#include "SimplePathTracer.hpp"

// 大作业 A1 · M4：让框架自带的 SimplePathTracer 也支持 UI 上的 "Save Image"。
// 导出代码与 ray_tracing 组件共用同一份（code/include/RenderExport.hpp）——
// M4 需要它来出"同门对比图"：框架自带的暴力路径追踪（无 NEE/MIS/RR）
// 与本组件的 PathTracing 在同场景、同 spp 下的噪声对比。
#include "RenderExport.hpp"

using namespace std;
using namespace NRenderer;

namespace SimplePathTracer
{
    /**
     * 简单路径追踪渲染器适配器
     * 实现RenderComponent接口，作为渲染器与系统的桥梁
     */
    class Adapter : public RenderComponent
    {
        /**
         * 执行渲染
         * @param spScene 场景共享指针
         */
        void render(SharedScene spScene) {
            // 创建路径追踪渲染器
            SimplePathTracerRenderer renderer{spScene};
            
            // 执行渲染
            auto renderResult = renderer.render();
            auto [ pixels, width, height ]  = renderResult;

            // 大作业 A1 · M4：与 ray_tracing 组件一致的结果保存行为
            if (spScene->renderOption.saveImage) {
                Export::writeNamed(pixels, width, height,
                                   spScene->renderOption.saveDir,
                                   spScene->renderOption.saveFileName);
            }
            else {
                Export::ifRequested(pixels, width, height);
            }

            // 将结果设置到屏幕
            getServer().screen.set(pixels, width, height);
            
            // 释放渲染结果内存
            renderer.release(renderResult);
        }
    };
}

// 渲染器描述信息
const static string description = 
    "A Simple Path Tracer. "
    "Only some simple primitives and materials(Lambertian) are supported."
    "\nPlease use scene file : ray_tracing_pt_simple.scn"
    "\n(大作业 A1 · M4: 作为\"框架自带的暴力路径追踪\"基线，与本组件的 PathTracing 对比)";

// 注册渲染器到系统
REGISTER_RENDERER(SimplePathTracer, description, SimplePathTracer::Adapter);
