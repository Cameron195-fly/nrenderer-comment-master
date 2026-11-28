// 加速前后性能对比 —— 适配器（实验三）
// 一次渲染中先后用"直接遍历"和"KD-Tree"两种方式渲染同一个场景，
// 把两次的耗时、求交次数、加速比以及两张图像的差异输出到日志面板，
// 屏幕上显示 KD-Tree 版本的结果，方便直接截图完成性能对比实验。
#include "server/Server.hpp"
#include "component/RenderComponent.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <tuple>

#include "RayTracer.hpp"
#include "VertexTransformer.hpp"

using namespace std;
using namespace NRenderer;

namespace RayTracing
{
    // 带千位分隔符的整数
    static string formatCount(size_t value) {
        string str = to_string(value);
        string out;
        int count = 0;
        for (int i = (int)str.size() - 1; i >= 0; i--) {
            out.push_back(str[i]);
            count++;
            if (count % 3 == 0 && i > 0) out.push_back(',');
        }
        return string(out.rbegin(), out.rend());
    }

    // 浮点数格式化
    static string formatFloat(double value, const char* fmt) {
        char buffer[128];
        snprintf(buffer, sizeof(buffer), fmt, value);
        return string(buffer);
    }

    class CompareAdapter : public RenderComponent
    {
    public:
        void render(SharedScene spScene) override
        {
            auto& logger = getServer().logger;

            // 只做一次顶点变换，保证两遍渲染使用的是同一份世界坐标数据
            VertexTransformer::exec(spScene);

            const unsigned int width = spScene->renderOption.width;
            const unsigned int height = spScene->renderOption.height;

            logger.log("[对比] 开始渲染：第一遍不使用加速结构，第二遍使用 KD-Tree，请耐心等待...");

            // ---------------- 第一遍：不使用加速结构 ----------------
            RayTracer bruteForce{spScene, false};
            auto bruteResult = bruteForce.render();
            RGBA* brutePixels = get<0>(bruteResult);
            const RenderStats bruteStats = bruteForce.getStats();
            const double bruteSeconds = bruteForce.getTraceTime() / 1000.0;

            // ---------------- 第二遍：使用 KD-Tree ----------------
            RayTracer accelerated{spScene, true};
            auto acceleratedResult = accelerated.render();
            RGBA* accelPixels = get<0>(acceleratedResult);
            const RenderStats accelStats = accelerated.getStats();
            const double accelSeconds = accelerated.getTraceTime() / 1000.0;
            const double buildMs = accelerated.getBuildTime();

            // ---------------- 比较两张图像的差异 ----------------
            double maxDiff = 0.0;
            double sumDiff = 0.0;
            const size_t totalPixels = (size_t)width * height;
            for (size_t i = 0; i < totalPixels; i++) {
                for (int c = 0; c < 3; c++) {
                    const double d = fabs(double(brutePixels[i][c]) - double(accelPixels[i][c]));
                    if (d > maxDiff) maxDiff = d;
                    sumDiff += d;
                }
            }
            const double meanDiff = totalPixels > 0 ? sumDiff / double(totalPixels * 3) : 0.0;

            // ---------------- 输出对比报告 ----------------
            const double speedup = accelSeconds > 1e-9 ? bruteSeconds / accelSeconds : 0.0;
            const double testReduce = accelStats.primTests > 0
                ? double(bruteStats.primTests) / double(accelStats.primTests) : 0.0;

            logger.log("");
            logger.success("========== KD-Tree 加速前后性能对比 ==========");
            logger.log("场景: 三角形 " + formatCount(spScene->triangleBuffer.size())
                     + " 个, 球体 " + formatCount(spScene->sphereBuffer.size())
                     + " 个, 平面 " + formatCount(spScene->planeBuffer.size()) + " 个");
            logger.log("分辨率 " + to_string(width) + "x" + to_string(height)
                     + ", 每像素采样 " + to_string(spScene->renderOption.samplesPerPixel)
                     + ", 最大递归深度 " + to_string(spScene->renderOption.depth));
            logger.log("[不使用加速结构] 用时 " + formatFloat(bruteSeconds, "%.3f") + " s"
                     + ", 求交测试 " + formatCount(bruteStats.primTests) + " 次"
                     + ", 光线 " + formatCount(bruteStats.rays) + " 条");
            logger.log("[使用 KD-Tree ] 用时 " + formatFloat(accelSeconds, "%.3f") + " s"
                     + ", 求交测试 " + formatCount(accelStats.primTests) + " 次"
                     + ", 光线 " + formatCount(accelStats.rays) + " 条");
            logger.log("KD-Tree: 节点 " + formatCount(accelStats.kdNodes)
                     + " 个 (叶节点 " + formatCount(accelStats.kdLeaves)
                     + " 个, 最大深度 " + to_string(accelStats.kdDepth) + ")"
                     + ", 构建用时 " + formatFloat(buildMs, "%.2f") + " ms");
            logger.success("渲染速度提升 " + formatFloat(speedup, "%.2f") + " 倍"
                     + ", 求交测试次数减少 " + formatFloat(testReduce, "%.2f") + " 倍");
            logger.log("两种方式结果一致性: 最大通道差 " + formatFloat(maxDiff, "%.4f")
                     + ", 平均通道差 " + formatFloat(meanDiff, "%.6f"));
            logger.success("=============================================");

            // 屏幕上显示 KD-Tree 版本的结果
            getServer().screen.set(accelPixels, width, height);

            bruteForce.release(bruteResult);
            accelerated.release(acceleratedResult);
        }
    };
}

const static string compareDescription =
    "加速前后性能对比。\n"
    "一次渲染中先用【直接遍历所有物体】渲染一遍，再用【KD-Tree】渲染一遍，"
    "自动统计两次的渲染用时、求交测试次数、加速比，"
    "并检查两种方式的图像是否一致。\n"
    "屏幕上显示的是 KD-Tree 版本的结果，日志面板中是完整的对比数据。\n\n"
    "注意: 第一遍暴力求交可能很慢，建议把分辨率与采样数调小后再点击 Render";

// ---------------------------------------------------------------------------
// 注册渲染器 RayTracingCompare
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
    struct RayTracingCompareRegistrar
    {
        RayTracingCompareRegistrar()
        {
            try {
                getServer().componentFactory.registerComponent(
                    "Render", "RayTracingCompare", compareDescription,
                    []() -> NRenderer::SharedInstance { return std::make_shared<RayTracing::CompareAdapter>(); });
            }
            catch (const std::string& message) {
                // 万一被重复注册（例如同一个 DLL 被加载了两次），只记日志，不崩溃
                getServer().logger.warning(std::string("渲染器 RayTracingCompare 注册失败: ") + message);
            }
            catch (...) {
                getServer().logger.warning(std::string("渲染器 RayTracingCompare 注册失败: 未知异常"));
            }
        }
    };
    static const RayTracingCompareRegistrar rayTracingCompareRegistrarInstance;
}