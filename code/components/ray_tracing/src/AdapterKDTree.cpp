// 光线追踪 + KD-Tree 加速结构 —— 适配器（实验三）
#include "server/Server.hpp"
#include "component/RenderComponent.hpp"

#include "RayTracer.hpp"
#include "RenderExport.hpp"
#include "VertexTransformer.hpp"

using namespace std;
using namespace NRenderer;

namespace RayTracing
{
    class KdTreeAdapter : public RenderComponent
    {
    public:
        void render(SharedScene spScene) override {
            // 1. 把物体从局部坐标变换到世界坐标（顺便把网格展开成三角形）
            VertexTransformer::exec(spScene);
            // 2. 使用 KD-Tree 加速求交
            RayTracer tracer{spScene, true};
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

const static string kdTreeDescription =
    "光线追踪 + KD-Tree 加速结构。\n"
    "与 RayTracing 渲染器完全相同的渲染流程与光照模型，"
    "区别只在于求交时先与 KD-Tree 的节点包围盒求交，"
    "只对与光线相交的叶节点内的物体做求交测试。\n"
    "日志面板会输出节点数、最大深度、构建用时、求交次数与渲染用时。\n\n"
    "建议使用场景: resource/ray_tracing_area.scn（小场景）或 resource/ray_tracing_mesh.scn（4000 三角面，与 RayTracingBVH 对比）";

// ---------------------------------------------------------------------------
// 注册渲染器 RayTracingKDTree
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
    struct RayTracingKDTreeRegistrar
    {
        RayTracingKDTreeRegistrar()
        {
            try {
                getServer().componentFactory.registerComponent(
                    "Render", "RayTracingKDTree", kdTreeDescription,
                    []() -> NRenderer::SharedInstance { return std::make_shared<RayTracing::KdTreeAdapter>(); });
            }
            catch (const std::string& message) {
                // 万一被重复注册（例如同一个 DLL 被加载了两次），只记日志，不崩溃
                getServer().logger.warning(std::string("渲染器 RayTracingKDTree 注册失败: ") + message);
            }
            catch (...) {
                getServer().logger.warning(std::string("渲染器 RayTracingKDTree 注册失败: 未知异常"));
            }
        }
    };
    static const RayTracingKDTreeRegistrar rayTracingKDTreeRegistrarInstance;
}