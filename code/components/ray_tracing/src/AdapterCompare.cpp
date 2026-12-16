// 加速前后性能对比 —— 适配器（实验三 → 大作业 A1 · M5 扩展）
// 一次渲染中先后用「直接遍历」「KD-Tree」「BVH(SAH)」三种方式渲染同一个场景，
// 把三者的耗时、求交次数、加速比以及图像差异输出到日志面板，
// 屏幕上显示 KD-Tree 版本的结果（与实验三的行为保持一致）。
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

    // 逐像素比较两张图（返回最大通道差与平均通道差）
    static void compareImages(const RGBA* a, const RGBA* b, size_t totalPixels,
                              double& maxDiff, double& meanDiff) {
        maxDiff = 0.0;
        double sumDiff = 0.0;
        for (size_t i = 0; i < totalPixels; i++) {
            for (int c = 0; c < 3; c++) {
                const double d = fabs(double(a[i][c]) - double(b[i][c]));
                if (d > maxDiff) maxDiff = d;
                sumDiff += d;
            }
        }
        meanDiff = totalPixels > 0 ? sumDiff / double(totalPixels * 3) : 0.0;
    }

    class CompareAdapter : public RenderComponent
    {
    public:
        void render(SharedScene spScene) override
        {
            auto& logger = getServer().logger;

            // 只做一次顶点变换，保证几遍渲染使用的是同一份世界坐标数据
            VertexTransformer::exec(spScene);

            const unsigned int width = spScene->renderOption.width;
            const unsigned int height = spScene->renderOption.height;
            const size_t totalPixels = (size_t)width * height;

            logger.log("[对比] 开始渲染：四种方式各渲一遍 —— ① 直接遍历 ② KD-Tree(中位数) ③ KD-Tree(SAH) ④ BVH(SAH)，请耐心等待...");

            // ---------------- ① 不使用加速结构 ----------------
            RayTracer bruteForce{spScene, false};
            auto bruteResult = bruteForce.render();
            RGBA* brutePixels = get<0>(bruteResult);
            const RenderStats bruteStats = bruteForce.getStats();
            const double bruteSeconds = bruteForce.getTraceTime() / 1000.0;

            // ---------------- ② 使用 KD-Tree（实验三） ----------------
            RayTracer kdTree{spScene, true, false};
            auto kdResult = kdTree.render();
            RGBA* kdPixels = get<0>(kdResult);
            const RenderStats kdStats = kdTree.getStats();
            const double kdSeconds = kdTree.getTraceTime() / 1000.0;
            const double kdBuildMs = kdTree.getBuildTime();

            // ---------------- ②b 使用 KD-Tree（SAH 划分）（M5 新增对照） ----------------
            RayTracer kdSah{spScene, true, false};
            kdSah.setKdUseSah(true);
            auto kdSahResult = kdSah.render();
            RGBA* kdSahPixels = get<0>(kdSahResult);
            const RenderStats kdSahStats = kdSah.getStats();
            const double kdSahSeconds = kdSah.getTraceTime() / 1000.0;
            const double kdSahBuildMs = kdSah.getBuildTime();

            // ---------------- ③ 使用 BVH(SAH)（M5） ----------------
            RayTracer bvh{spScene, true, true};
            auto bvhResult = bvh.render();
            RGBA* bvhPixels = get<0>(bvhResult);
            const RenderStats bvhStats = bvh.getStats();
            const double bvhSeconds = bvh.getTraceTime() / 1000.0;
            const double bvhBuildMs = bvh.getBuildTime();

            // ---------------- 比较图像的差异 ----------------
            double maxDiffBK = 0.0, meanDiffBK = 0.0;
            compareImages(brutePixels, kdPixels, totalPixels, maxDiffBK, meanDiffBK);
            double maxDiffBB = 0.0, meanDiffBB = 0.0;
            compareImages(brutePixels, bvhPixels, totalPixels, maxDiffBB, meanDiffBB);
            double maxDiffKB = 0.0, meanDiffKB = 0.0;
            compareImages(kdPixels, bvhPixels, totalPixels, maxDiffKB, meanDiffKB);
            double maxDiffKS = 0.0, meanDiffKS = 0.0;
            compareImages(kdPixels, kdSahPixels, totalPixels, maxDiffKS, meanDiffKS);

            // ---------------- 输出对比报告 ----------------
            const double kdSpeedup  = kdSeconds  > 1e-9 ? bruteSeconds / kdSeconds  : 0.0;
            const double bvhSpeedup = bvhSeconds > 1e-9 ? bruteSeconds / bvhSeconds : 0.0;
            const double kdBvhSpeedup = bvhSeconds > 1e-9 ? kdSeconds / bvhSeconds : 0.0;

            const double kdTestReduce = kdStats.primTests > 0
                ? double(bruteStats.primTests) / double(kdStats.primTests) : 0.0;
            const double bvhTestReduce = bvhStats.primTests > 0
                ? double(bruteStats.primTests) / double(bvhStats.primTests) : 0.0;
            const double kdBvhTestReduce = bvhStats.primTests > 0
                ? double(kdStats.primTests) / double(bvhStats.primTests) : 0.0;

            logger.log("");
            logger.success("========== 加速结构性能对比（实验三 KD-Tree  +  M5 BVH-SAH）==========");
            logger.log("场景: 三角形 " + formatCount(spScene->triangleBuffer.size())
                     + " 个, 球体 " + formatCount(spScene->sphereBuffer.size())
                     + " 个, 平面 " + formatCount(spScene->planeBuffer.size()) + " 个");
            logger.log("分辨率 " + to_string(width) + "x" + to_string(height)
                     + ", 每像素采样 " + to_string(spScene->renderOption.samplesPerPixel)
                     + ", 最大递归深度 " + to_string(spScene->renderOption.depth));
            logger.log("[不使用加速结构] 用时 " + formatFloat(bruteSeconds, "%.3f") + " s"
                     + ", 求交测试 " + formatCount(bruteStats.primTests) + " 次"
                     + ", 光线 " + formatCount(bruteStats.rays) + " 条");
            logger.log("[使用 KD-Tree ] 用时 " + formatFloat(kdSeconds, "%.3f") + " s"
                     + ", 求交测试 " + formatCount(kdStats.primTests) + " 次"
                     + ", 光线 " + formatCount(kdStats.rays) + " 条");
            logger.log("[使用 BVH-SAH ] 用时 " + formatFloat(bvhSeconds, "%.3f") + " s"
                     + ", 求交测试 " + formatCount(bvhStats.primTests) + " 次"
                     + ", 光线 " + formatCount(bvhStats.rays) + " 条");
            logger.log("KD-Tree: 节点 " + formatCount(kdStats.kdNodes)
                     + " 个 (叶节点 " + formatCount(kdStats.kdLeaves)
                     + " 个, 最大深度 " + to_string(kdStats.kdDepth) + ")"
                     + ", 构建用时 " + formatFloat(kdBuildMs, "%.2f") + " ms");
            logger.log("[使用 KD-SAH  ] 用时 " + formatFloat(kdSahSeconds, "%.3f") + " s"
                     + ", 求交测试 " + formatCount(kdSahStats.primTests) + " 次"
                     + ", 光线 " + formatCount(kdSahStats.rays) + " 条");
            logger.log("KD-SAH : 节点 " + formatCount(kdSahStats.kdNodes)
                     + " 个 (叶节点 " + formatCount(kdSahStats.kdLeaves)
                     + " 个, 最大深度 " + to_string(kdSahStats.kdDepth) + ")"
                     + ", 构建用时 " + formatFloat(kdSahBuildMs, "%.2f") + " ms");
            logger.log("BVH-SAH: 节点 " + formatCount(bvhStats.bvhNodes)
                     + " 个 (叶节点 " + formatCount(bvhStats.bvhLeaves)
                     + " 个, 最大深度 " + to_string(bvhStats.bvhDepth) + ")"
                     + ", 构建用时 " + formatFloat(bvhBuildMs, "%.2f") + " ms");
            const double kdSahSpeedup = kdSahSeconds > 1e-9 ? bruteSeconds / kdSahSeconds : 0.0;
            const double kdSahTestReduce = kdSahStats.primTests > 0
                ? double(bruteStats.primTests) / double(kdSahStats.primTests) : 0.0;
            logger.success("KD-SAH   加速 " + formatFloat(kdSahSpeedup, "%.2f") + " 倍"
                     + ", 求交测试减少 " + formatFloat(kdSahTestReduce, "%.2f") + " 倍");
            logger.log("图像一致性 KD(中位) vs KD(SAH): 最大通道差 " + formatFloat(maxDiffKS, "%.4f")
                     + ", 平均通道差 " + formatFloat(meanDiffKS, "%.6f"));
            logger.success("KD-Tree 加速 " + formatFloat(kdSpeedup, "%.2f") + " 倍"
                     + ", 求交测试减少 " + formatFloat(kdTestReduce, "%.2f") + " 倍");
            logger.success("BVH-SAH 加速 " + formatFloat(bvhSpeedup, "%.2f") + " 倍"
                     + ", 求交测试减少 " + formatFloat(bvhTestReduce, "%.2f") + " 倍");
            logger.log("KD-Tree  vs BVH-SAH: 用时比(KD/BVH) " + formatFloat(kdBvhSpeedup, "%.3f")
                     + ", 求交测试比(KD/BVH) " + formatFloat(kdBvhTestReduce, "%.3f"));
            logger.log("图像一致性 暴力 vs KD : 最大通道差 " + formatFloat(maxDiffBK, "%.4f")
                     + ", 平均通道差 " + formatFloat(meanDiffBK, "%.6f"));
            logger.log("图像一致性 暴力 vs BVH: 最大通道差 " + formatFloat(maxDiffBB, "%.4f")
                     + ", 平均通道差 " + formatFloat(meanDiffBB, "%.6f"));
            logger.log("图像一致性 KD   vs BVH: 最大通道差 " + formatFloat(maxDiffKB, "%.4f")
                     + ", 平均通道差 " + formatFloat(meanDiffKB, "%.6f"));
            logger.success("====================================================================");

            // 屏幕上显示 KD-Tree 版本的结果（与实验三一致）
            getServer().screen.set(kdPixels, width, height);

            bruteForce.release(bruteResult);
            kdTree.release(kdResult);
            kdSah.release(kdSahResult);
            bvh.release(bvhResult);
        }
    };
}

const static string compareDescription =
    "加速结构性能对比（实验三 + 大作业 A1 · M5 扩展）。\n"
    "一次渲染中用三种方式各渲一遍：\n"
    "  ① 直接遍历所有物体\n"
    "  ② KD-Tree（实验三，中位数划分）\n"
    "  ③ BVH(SAH)（M5，分桶表面积启发式划分）\n"
    "自动统计三者的渲染用时、求交测试次数、加速比、节点/叶节点/最大深度/构建用时，\n"
    "并检查三张图两两之间的最大通道差与平均通道差。\n"
    "屏幕上显示的是 KD-Tree 版本的结果，日志面板中是完整的对比数据。\n\n"
    "注意: 第一遍暴力求交在三角面多的场景里很慢，建议把分辨率与采样数调小后再点 Render";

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
                getServer().logger.warning(std::string("渲染器 RayTracingCompare 注册失败: ") + message);
            }
            catch (...) {
                getServer().logger.warning(std::string("渲染器 RayTracingCompare 注册失败: 未知异常"));
            }
        }
    };
    static const RayTracingCompareRegistrar rayTracingCompareRegistrarInstance;
}
