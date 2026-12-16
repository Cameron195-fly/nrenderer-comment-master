// 光线追踪 + BVH(SAH) 加速结构 —— 适配器（大作业 A1 · M5）
//
// 与 RayTracingKDTree 的区别只在加速结构：一个是实验三的 KD-Tree（中位数划分），
// 一个是 M5 的 BVH（分桶 SAH 划分）。两者的 render()/光照模型/积分器完全一致，
// 因此可以通过同一场景、同一参数下的用时与求交次数直接比较两种加速结构。
#include "server/Server.hpp"
#include "component/RenderComponent.hpp"

#include "RayTracer.hpp"
#include "RenderExport.hpp"
#include "VertexTransformer.hpp"

using namespace std;
using namespace NRenderer;

namespace RayTracing
{
    class BvhAdapter : public RenderComponent
    {
    public:
        void render(SharedScene spScene) override {
            // 1. 把物体从局部坐标变换到世界坐标（顺便把网格展开成三角形）
            VertexTransformer::exec(spScene);
            // 2. 使用 BVH(SAH) 加速求交（useAccel=true, useBvh=true）
            RayTracer tracer{spScene, true, true};
            auto result = tracer.render();
            // 3. 把结果送到屏幕
            auto [pixels, width, height] = result;
            // 结果保存（与 RayTracing / RayTracingKDTree 一致，见 Export::writeNamed）
            if (spScene->renderOption.saveImage) {
                Export::writeNamed(pixels, width, height, spScene->renderOption.saveDir, spScene->renderOption.saveFileName);
            }
            else {
                Export::ifRequested(pixels, width, height);
            }
            // 大作业 A1 · M6：需要时再写一份**线性 HDR**（.pfm，与 PNG 同名）
            if (spScene->renderOption.saveHdr) {
                Export::writeNamedPfm(tracer.getLinearPixels(), width, height,
                                      spScene->renderOption.saveDir, spScene->renderOption.saveFileName);
            }
            getServer().screen.set(pixels, width, height);
            tracer.release(result);
        }
    };
}

const static string bvhDescription =
    "光线追踪 + BVH(SAH) 加速结构（大作业 A1 · M5）。\n"
    "与 RayTracingKDTree 相同的渲染流程与光照模型，只是把加速结构换成\n"
    "BVH（Bounding Volume Hierarchy）+ 分桶 SAH 划分：\n"
    "  - 只切物体集合，每个图元只属于一个叶节点，不会被重复测试；\n"
    "  - 划分位置按表面积启发式代价挑选（3 个轴 × 12 个桶）。\n"
    "日志会输出节点数、叶节点数、最大深度、构建用时、求交次数与渲染用时，\n"
    "可与 KD-Tree 版本在同一场景下直接对比。\n\n"
    "建议使用场景: resource/ray_tracing_mesh.scn（4000 个三角形，加速结构的差别才明显）";

namespace
{
    struct RayTracingBvhRegistrar
    {
        RayTracingBvhRegistrar()
        {
            try {
                getServer().componentFactory.registerComponent(
                    "Render", "RayTracingBVH", bvhDescription,
                    []() -> NRenderer::SharedInstance { return std::make_shared<RayTracing::BvhAdapter>(); });
            }
            catch (const std::string& message) {
                getServer().logger.warning(std::string("渲染器 RayTracingBVH 注册失败: ") + message);
            }
            catch (...) {
                getServer().logger.warning(std::string("渲染器 RayTracingBVH 注册失败: 未知异常"));
            }
        }
    };
    static const RayTracingBvhRegistrar rayTracingBvhRegistrarInstance;
}
