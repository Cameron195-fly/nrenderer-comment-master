// 基础光线追踪渲染器实现（实验三）
#include "RayTracer.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <tuple>

#include "server/Server.hpp"

namespace RayTracing
{
    // --------------------------- 一些格式化小工具 ---------------------------
    // 把数字格式化成带千位分隔符的形式，便于阅读求交次数
    static string formatNumber(size_t value) {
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

    // 秒数格式化
    static string formatSeconds(double seconds) {
        char buffer[64];
        snprintf(buffer, sizeof(buffer), "%.3f", seconds);
        return string(buffer);
    }

    // 毫秒数格式化
    static string formatMilliseconds(double milliseconds) {
        char buffer[64];
        snprintf(buffer, sizeof(buffer), "%.2f", milliseconds);
        return string(buffer);
    }

    // 菲涅尔项（Schlick 近似）：cosTheta 为入射角的余弦
    static float fresnelSchlick(float cosTheta, float etaI, float etaT) {
        float r0 = (etaI - etaT) / (etaI + etaT);
        r0 = r0 * r0;
        const float c = 1.f - cosTheta;
        return r0 + (1.f - r0) * c * c * c * c * c;
    }

    // 把非法数值（NaN、无穷大）清理成 0
    static inline float sanitize(float v) {
        if (!std::isfinite(v)) return 0.f;
        if (v < 0.f) return 0.f;
        return v;
    }

    // ------------------------------- 构造函数 -------------------------------
    RayTracer::RayTracer(SharedScene spScene, bool useAccel)
        : spScene               (spScene)
        , scene                 (*spScene)
        , camera                (spScene->camera)
        , useAccel              (useAccel)
    {}

    // --------------------------------- 渲染 ---------------------------------
    auto RayTracer::render() -> RenderResult {
        renderWidth = scene.renderOption.width;
        renderHeight = scene.renderOption.height;
        if (renderWidth == 0) renderWidth = 1;
        if (renderHeight == 0) renderHeight = 1;

        // 每像素采样数（抗锯齿）与最大递归深度
        samples = (int)scene.renderOption.samplesPerPixel;
        if (samples < 1) samples = 1;
        if (samples > 64) samples = 64;
        maxDepth = (int)scene.renderOption.depth;
        if (maxDepth < 0) maxDepth = 0;
        if (maxDepth > 16) maxDepth = 16;

        RGBA* pixels = new RGBA[(size_t)renderWidth * renderHeight];

        // 为每个材质创建对应的着色器
        shaderPrograms.clear();
        ShaderCreator shaderCreator{};
        for (auto& material : scene.materials) {
            shaderPrograms.push_back(shaderCreator.create(material, scene.textures));
        }

        // 构建 KD-Tree 加速结构
        if (useAccel) {
            buildAccelerationStructure();
        }
        else {
            kdTree.clear();
            buildTimeMs = 0.0;
        }

        // 决定渲染线程数
        threadNum = std::thread::hardware_concurrency();
        if (threadNum == 0) threadNum = 4;
        if (threadNum > 16) threadNum = 16;
        if (threadNum > renderHeight) threadNum = renderHeight;
        if (threadNum == 0) threadNum = 1;

        // 多线程：每个线程负责一部分行
        vector<RenderStats> threadStats(threadNum);
        vector<thread> threads;
        threads.reserve(threadNum);

        const auto startTime = chrono::steady_clock::now();
        for (unsigned int i = 0; i < threadNum; i++) {
            threads.emplace_back(&RayTracer::renderTask, this, pixels,
                                 (int)renderWidth, (int)renderHeight,
                                 (int)i, (int)threadNum, std::ref(threadStats[i]));
        }
        for (auto& t : threads) t.join();
        const auto endTime = chrono::steady_clock::now();
        traceTimeMs = chrono::duration<double, std::milli>(endTime - startTime).count();

        // 合并各线程的统计信息
        RenderStats merged;
        for (auto& s : threadStats) merged.add(s);
        merged.kdNodes  = useAccel ? kdTree.getNodeNum()  : 0;
        merged.kdLeaves = useAccel ? kdTree.getLeafNum()  : 0;
        merged.kdDepth  = useAccel ? kdTree.getMaxDepth() : 0;
        stats = merged;

        logStatistics();

        return {pixels, renderWidth, renderHeight};
    }

    // 释放渲染结果
    void RayTracer::release(const RenderResult& r) {
        auto [pixels, width, height] = r;
        delete[] pixels;
    }

    // 渲染任务：处理 offset、offset+step、... 这些扫描行
    void RayTracer::renderTask(RGBA* pixels, int width, int height, int offset, int step, RenderStats& threadStats) {
        // 每个线程使用独立的随机数发生器，相同种子保证两次渲染结果一致（便于比较）
        Random random(20240517u + (unsigned int)offset * 7919u);

        for (int i = offset; i < height; i += step) {
            for (int j = 0; j < width; j++) {
                Vec3 color{0.f, 0.f, 0.f};
                for (int k = 0; k < samples; k++) {
                    float x, y;
                    if (samples == 1) {
                        // 单采样时取像素中心
                        x = (float(j) + 0.5f) / float(width);
                        y = (float(i) + 0.5f) / float(height);
                    }
                    else {
                        // 多重采样：像素内部抖动，实现抗锯齿；光圈大于 0 时同时做景深采样
                        float rx = random.next();
                        float ry = random.next();
                        x = (float(j) + rx) / float(width);
                        y = (float(i) + ry) / float(height);
                    }
                    Ray ray = (samples > 1)
                        ? camera.shoot(x, y, random.next(), random.next())
                        : camera.shoot(x, y);
                    threadStats.primaryRays++;
                    color += trace(ray, 0, threadStats);
                }
                color /= float(samples);

                // 颜色后处理：清理非法值 -> 截断到 [0,1] -> 伽马校正
                color = Vec3{sanitize(color.x), sanitize(color.y), sanitize(color.z)};
                color = NRenderer::clamp(color);
                color = gamma(color);

                // 注意：图像坐标系的原点在左上角，而屏幕缓冲区的原点在左下角，因此需要翻转
                pixels[(height - i - 1) * width + j] = RGBA{color, 1.f};
            }
        }
    }

    // 递归追踪一条光线
    RGB RayTracer::trace(const Ray& ray, int depth, RenderStats& threadStats) {
        threadStats.rays++;

        // 达到最大递归深度，不再继续追踪
        if (depth > maxDepth) return Vec3{0.f, 0.f, 0.f};

        // 1. 求最近交点
        HitRecord record = closestHit(ray, RT_EPSILON, RT_INFINITY, threadStats);
        if (!record) {
            // 没有打到任何物体：返回环境光作为背景
            return scene.ambient.constant;
        }

        const Vec3 hitPoint = record->hitPoint;
        if (glm::length(record->normal) < 1e-8f) return Vec3{0.f, 0.f, 0.f};
        const Vec3 geomNormal = glm::normalize(record->normal);

        const Vec3 in = -ray.direction;                       // 交点指向视点
        Vec3 normal = geomNormal;                             // 着色法线
        if (glm::dot(normal, in) < 0.f) normal = -normal;     // 让法线朝向视点一侧

        // 取出该交点对应的材质着色器
        const Handle material = record->material;
        if (!material.valid() || material.index() >= shaderPrograms.size()) return Vec3{0.f, 0.f, 0.f};
        const SharedShader& shader = shaderPrograms[material.index()];
        if (!shader) return Vec3{0.f, 0.f, 0.f};

        RGB color{0.f, 0.f, 0.f};

        // 2. 直接光照：遍历所有点光源，并发射阴影光线做遮挡判断
        for (const auto& light : scene.pointLightBuffer) {
            const Vec3 lightVector = light.position - hitPoint;
            const float distance = glm::length(lightVector);
            if (distance <= RT_EPSILON) continue;
            const Vec3 lightDir = lightVector / distance;

            // 光源在表面背面，不产生光照
            if (glm::dot(normal, lightDir) <= 0.f) continue;

            // 阴影光线：从交点向光源方向发射，若到达光源前命中任何物体则处于阴影中
            threadStats.shadowRays++;
            const float shadowOriginOffset = RT_EPSILON * 8.f;
            const Ray shadowRay{hitPoint + normal * shadowOriginOffset, lightDir};
            HitRecord shadowRecord = closestHit(shadowRay, RT_EPSILON, distance - shadowOriginOffset, threadStats);
            if (shadowRecord) continue;

            color += shader->directLight(in, lightDir, normal) * light.intensity;
        }

        // 3. 递归追踪反射光线（镜面/金属材质）
        if (shader->isMirror() && depth < maxDepth) {
            const Vec3 reflectDir = glm::normalize(glm::reflect(ray.direction, normal));
            threadStats.reflectRays++;
            const Ray reflectRay{hitPoint + normal * (RT_EPSILON * 8.f), reflectDir};
            color += shader->mirrorColor() * trace(reflectRay, depth + 1, threadStats);
        }
        // 4. 递归追踪折射光线（透明介质），同时按菲涅尔系数叠加反射
        else if (shader->isDielectric() && depth < maxDepth) {
            float etaIor = shader->ior();
            if (etaIor < 1.0001f) etaIor = 1.5f;

            // 判断光线是从外部射入还是从介质内部射出（此时法线要反向）
            const bool inside = glm::dot(ray.direction, geomNormal) > 0.f;
            const Vec3 n = inside ? -geomNormal : geomNormal;      // 与入射光线相对的法线
            const float etaI = inside ? etaIor : 1.f;             // 入射介质折射率
            const float etaT = inside ? 1.f : etaIor;             // 出射介质折射率

            // 反射光线
            const Vec3 reflectDir = glm::normalize(glm::reflect(ray.direction, n));
            // 菲涅尔反射比例（斯涅尔定律的近似）
            const float cosI = NRenderer::clamp(glm::dot(-ray.direction, n));
            const float fresnel = fresnelSchlick(cosI, etaI, etaT);

            RGB result{0.f, 0.f, 0.f};

            // 折射光线：斯涅尔定律
            //   T = eta * I + (eta * cosI - sqrt(1 - eta^2 (1 - cosI^2))) * N
            const float eta = etaI / etaT;
            const float k = 1.f - eta * eta * (1.f - cosI * cosI);
            if (k > 0.f) {
                const Vec3 refractDir = glm::normalize(eta * ray.direction + (eta * cosI - sqrtf(k)) * n);
                threadStats.refractRays++;
                const Ray refractRay{hitPoint - n * (RT_EPSILON * 8.f), refractDir};
                result += shader->transmittance() * trace(refractRay, depth + 1, threadStats) * (1.f - fresnel);
            }
            // k <= 0 表示没有实数解（全内反射），此时只有反射光线

            threadStats.reflectRays++;
            const Ray reflectRay{hitPoint + n * (RT_EPSILON * 8.f), reflectDir};
            result += trace(reflectRay, depth + 1, threadStats) * fresnel;

            color += result;
        }

        return color;
    }

    // 求最近交点
    HitRecord RayTracer::closestHit(const Ray& ray, float tMin, float tMax, RenderStats& threadStats) {
        HitRecord best = getMissRecord();
        float bestT = tMax;

        // 平面是无限大的，无法放进 KD-Tree，直接遍历（场景中平面数量很少）
        for (const auto& plane : scene.planeBuffer) {
            threadStats.primTests++;
            auto record = Intersection::xPlane(ray, plane, tMin, bestT);
            if (record && record->t < bestT) {
                bestT = record->t;
                best = record;
            }
        }

        // 使用 KD-Tree 加速
        if (useAccel && !kdTree.empty()) {
            float currentT = bestT;
            kdTree.intersect(ray, scene, tMin, bestT, best, currentT, threadStats);
            bestT = currentT;
            return best;
        }

        // 不使用加速结构：遍历场景中所有物体（暴力求交）
        for (const auto& sphere : scene.sphereBuffer) {
            // 半径为 0 的球体是无效几何体，加速结构里也会跳过，这里保持一致
            if (sphere.radius <= 0.f) continue;
            threadStats.primTests++;
            auto record = Intersection::xSphere(ray, sphere, tMin, bestT);
            if (record && record->t < bestT) {
                bestT = record->t;
                best = record;
            }
        }
        for (const auto& triangle : scene.triangleBuffer) {
            threadStats.primTests++;
            auto record = Intersection::xTriangle(ray, triangle, tMin, bestT);
            if (record && record->t < bestT) {
                bestT = record->t;
                best = record;
            }
        }

        return best;
    }

    // 伽马校正
    RGB RayTracer::gamma(const RGB& rgb) const {
        return glm::sqrt(rgb);
    }

    // 收集参与加速的几何体（球体与三角形）
    void RayTracer::collectPrimitives(vector<Primitive>& primList) const {
        primList.clear();
        primList.reserve(scene.sphereBuffer.size() + scene.triangleBuffer.size());

        for (size_t i = 0; i < scene.sphereBuffer.size(); i++) {
            const Sphere& sphere = scene.sphereBuffer[i];
            if (sphere.radius <= 0.f) continue;
            Primitive prim;
            prim.type = PrimType::SPHERE;
            prim.index = (int)i;
            prim.box = Intersection::sphereBounds(sphere);
            prim.centroid = sphere.position;
            primList.push_back(prim);
        }

        for (size_t i = 0; i < scene.triangleBuffer.size(); i++) {
            const Triangle& triangle = scene.triangleBuffer[i];
            Primitive prim;
            prim.type = PrimType::TRIANGLE;
            prim.index = (int)i;
            prim.box = Intersection::triangleBounds(triangle);
            prim.centroid = prim.box.center();
            primList.push_back(prim);
        }
    }

    // 构建加速结构
    void RayTracer::buildAccelerationStructure() {
        vector<Primitive> primList;
        collectPrimitives(primList);
        // 叶节点阈值 4，最大深度 32，使用中位数划分（想尝试 SAH 可把最后一个参数改成 true）
        kdTree.build(primList, 4, 32, false);
        buildTimeMs = kdTree.getBuildTime();
    }

    // 输出统计信息到日志面板，便于比较加速前后的性能
    void RayTracer::logStatistics() const {
        auto& logger = getServer().logger;

        logger.log("[RayTracing] 场景: 三角形 " + formatNumber(scene.triangleBuffer.size())
                 + " 个, 球体 " + formatNumber(scene.sphereBuffer.size())
                 + " 个, 平面 " + formatNumber(scene.planeBuffer.size())
                 + " 个, 点光源 " + formatNumber(scene.pointLightBuffer.size()) + " 个");

        logger.log("[RayTracing] 分辨率 " + to_string(renderWidth) + "x" + to_string(renderHeight)
                 + ", 每像素采样 " + to_string(samples)
                 + ", 最大递归深度 " + to_string(maxDepth)
                 + ", 渲染线程 " + to_string(threadNum));

        if (useAccel && !kdTree.empty()) {
            logger.log("[RayTracing] 加速结构: KD-Tree, 节点 " + formatNumber(stats.kdNodes)
                     + " 个 (叶节点 " + formatNumber(stats.kdLeaves)
                     + " 个, 最大深度 " + to_string(stats.kdDepth) + ")"
                     + ", 构建用时 " + formatMilliseconds(buildTimeMs) + " ms");
        }
        else {
            logger.log("[RayTracing] 加速结构: 未使用（直接遍历所有物体求交）");
        }

        // 平均每条光线需要做多少次求交测试（越小说明加速效果越好）
        double avgTests = stats.rays > 0 ? double(stats.primTests) / double(stats.rays) : 0.0;
        char buffer[128];
        snprintf(buffer, sizeof(buffer), "%.2f", avgTests);

        logger.success("[RayTracing] 渲染完成: 用时 " + formatSeconds(traceTimeMs / 1000.0) + " s"
                     + ", 光线 " + formatNumber(stats.rays) + " 条"
                     + ", 求交测试 " + formatNumber(stats.primTests) + " 次"
                     + ", 平均每条光线 " + string(buffer) + " 次");

        if (useAccel && !kdTree.empty()) {
            logger.log("[RayTracing] KD-Tree 遍历: 节点访问 " + formatNumber(stats.nodeVisits)
                     + " 次, 包围盒测试 " + formatNumber(stats.boxTests) + " 次");
        }
    }
}
