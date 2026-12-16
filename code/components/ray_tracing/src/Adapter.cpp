// 基础光线追踪渲染器（不使用加速结构）—— 适配器（实验三）
#include "server/Server.hpp"
#include "component/RenderComponent.hpp"

#include "RayTracer.hpp"
#include "RenderExport.hpp"
#include "VertexTransformer.hpp"

using namespace std;
using namespace NRenderer;

namespace RayTracing
{
    class BruteForceAdapter : public RenderComponent
    {
    public:
        void render(SharedScene spScene) override {
            // 1. 把物体从局部坐标变换到世界坐标（顺便把网格展开成三角形）
            VertexTransformer::exec(spScene);
            // 2. 不使用加速结构，直接遍历所有物体求交
            RayTracer tracer{spScene, false};
            auto result = tracer.render();
            // 3. 把结果送到屏幕显示
            auto [pixels, width, height] = result;
            // A1 M1: export the rendered image when "Save Image" is checked (see Export::writeNamed)
            if (spScene->renderOption.saveImage) {
                Export::writeNamed(pixels, width, height, spScene->renderOption.saveDir, spScene->renderOption.saveFileName);
            }
            else {
                Export::ifRequested(pixels, width, height);
            }
            // 大作业 A1 · M6：需要时再写一份线性 HDR（.pfm，与 PNG 同名）
            if (spScene->renderOption.saveHdr) {
                Export::writeNamedPfm(tracer.getLinearPixels(), width, height,
                                      spScene->renderOption.saveDir, spScene->renderOption.saveFileName);
            }
            getServer().screen.set(pixels, width, height);
            tracer.release(result);
        }
    };
}

const static string bruteForceDescription =
    "基础光线追踪渲染器（不使用加速结构）。\n"
    "支持: Lambert 漫反射、Phong 高光、导体镜面反射、玻璃折射、"
    "点光源软/硬阴影、递归追踪、每像素多重采样抗锯齿。\n"
    "求交方式: 遍历场景中所有三角形、球体与平面（对照组）。\n\n"
    "建议使用场景: resource/ray_tracing_area.scn（小场景）\n"
    "性能对比场景: resource/ray_tracing_mesh.scn（4000 个三角面，暴力求交很慢，用 RayTracingCompare 对齐 320x180/8spp）";

// ---------------------------------------------------------------------------
// 注册渲染器 RayTracing
//
// 这里没有用框架的 REGISTER_RENDERER 宏。该宏会在全局作用域定义结构体
// ComponentRegister（外部链接、构造函数是内联函数），而一个组件 DLL 里有多个
// .cpp 各自展开一次宏时，MSVC 链接器会把同名构造函数按 COMDAT 合并、只保留一份，
// 于是所有注册对象都调用同一个构造函数，同一个名字被重复注册，
// registerComponent 抛异常 -> 程序启动即崩溃。
// 把注册器放进匿名命名空间后，每个 .cpp 的注册器都是内部链接的独立符号，互不影响。
// ---------------------------------------------------------------------------
namespace
{
    struct RayTracingRegistrar
    {
        RayTracingRegistrar()
        {
            try {
                getServer().componentFactory.registerComponent(
                    "Render", "RayTracing", bruteForceDescription,
                    []() -> NRenderer::SharedInstance { return std::make_shared<RayTracing::BruteForceAdapter>(); });
            }
            catch (const std::string& message) {
                // 万一被重复注册（例如同一个 DLL 被加载了两次），只记日志，不崩溃
                getServer().logger.warning(std::string("渲染器 RayTracing 注册失败: ") + message);
            }
            catch (...) {
                getServer().logger.warning(std::string("渲染器 RayTracing 注册失败: 未知异常"));
            }
        }
    };
    static const RayTracingRegistrar rayTracingRegistrarInstance;
}