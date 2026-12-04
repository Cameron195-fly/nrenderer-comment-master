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
        // 大作业 A1 · M3：实验三遗留的上限是 64，GGX / 路径追踪需要更高的每像素采样数
        // （256~1024 很常见）。放宽到 4096，同时把被夹紧的情况打印出来，避免"界面上填了 256
        // 日志却显示 64"这种难以察觉的错位。
        const int kMaxSamples = 4096;
        if (samples > kMaxSamples) {
            getServer().logger.warning("[RayTracing] 每像素采样数被限制为 " + to_string(kMaxSamples)
                                     + "（请求 " + to_string(samples) + "）");
            samples = kMaxSamples;
        }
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

        // 大作业 A1 · M2：准备环境贴图（IBL）
        // 只有场景里声明了 Environment Map 且贴图句柄有效时才启用；
        // 场景没有 Ambient（ambient.type == CONSTANT）时完全不进这个分支，
        // 因此 M1 的场景与结果不受影响。
        envMap = EnvMap{};
        if (scene.ambient.type == NRenderer::Ambient::Type::ENVIROMENT_MAP &&
            scene.ambient.environmentMap.valid() &&
            scene.ambient.environmentMap.index() < scene.textures.size()) {
            envMap.tex = &scene.textures[scene.ambient.environmentMap.index()];
            envMap.width = (int)envMap.tex->width;
            envMap.height = (int)envMap.tex->height;
            if (envMap.valid()) {
                envMap.buildIrradiance();
                getServer().logger.log("[RayTracing] 环境贴图: "
                    + to_string(envMap.width) + "x" + to_string(envMap.height)
                    + ", 预计算辐照度网格 " + to_string(envMap.irradianceCells()) + " 格");
            }
            else {
                getServer().logger.warning("[RayTracing] 环境贴图无效，忽略 IBL");
            }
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
                    color += trace(ray, 0, random, threadStats);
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
    RGB RayTracer::trace(const Ray& ray, int depth, Random& rnd, RenderStats& threadStats) {
        threadStats.rays++;

        // 达到最大递归深度，不再继续追踪
        if (depth > maxDepth) return Vec3{0.f, 0.f, 0.f};

        // 1. 求最近交点
        HitRecord record = closestHit(ray, RT_EPSILON, RT_INFINITY, threadStats);
        if (!record) {
            // 没有打到任何物体：有环境贴图就返回贴图颜色作为背景，否则用常量环境光
            if (envMap.valid()) {
                threadStats.envMissRays++;
                return envMap.sample(ray.direction);
            }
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

        // 2. 直接光照：点光源 / 面积光（软阴影）/ 平行光 / 聚光灯
        //    （大作业 A1 · M1 把原来只处理点光源的循环抽成了 directLighting）
        color += directLighting(hitPoint, normal, in, shader, rnd, threadStats);

        // 环境光（IBL）的漫反射项：albedo * (E/π)，E/π 来自预计算的辐照度网格
        if (envMap.valid()) {
            const RGB albedo = shader->albedo();
            if (albedo.x > 0.f || albedo.y > 0.f || albedo.z > 0.f) {
                color += albedo * envMap.diffuseLight(normal);
                threadStats.envDiffuse++;
            }
        }

        // 3. GGX 微表面材质（大作业 A1 · M3）：从"确定性递归"改为"蒙特卡洛估计"
        //    (1) 直接光：仍用光源采样，BRDF 里包含 GGX 镜面瓣，因此直接光会带出高光；
        //    (2) 间接光：按 BRDF 重要性采样一个方向，乘以 f·cos/pdf 后递归。
        if (shader->isGgx()) {
            if (depth < maxDepth) {
                const BsdfSample bs = shader->sampleBsdf(in, normal, rnd.next(), rnd.next(), rnd.next());
                if (bs.valid) {
                    threadStats.ggxBsdfRays++;
                    const Ray nextRay{hitPoint + normal * (RT_EPSILON * 8.f), bs.direction};
                    color += trace(nextRay, depth + 1, rnd, threadStats) * bs.weight;
                }
            }
            return color;
        }

        // 4. 递归追踪反射光线（镜面/金属材质）
        if (shader->isMirror() && depth < maxDepth) {
            const Vec3 reflectDir = glm::normalize(glm::reflect(ray.direction, normal));
            threadStats.reflectRays++;
            const Ray reflectRay{hitPoint + normal * (RT_EPSILON * 8.f), reflectDir};
            color += shader->mirrorColor() * trace(reflectRay, depth + 1, rnd, threadStats);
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
                result += shader->transmittance() * trace(refractRay, depth + 1, rnd, threadStats) * (1.f - fresnel);
            }
            // k <= 0 表示没有实数解（全内反射），此时只有反射光线

            threadStats.reflectRays++;
            const Ray reflectRay{hitPoint + n * (RT_EPSILON * 8.f), reflectDir};
            result += trace(reflectRay, depth + 1, rnd, threadStats) * fresnel;

            color += result;
        }

        return color;
    }

    // ============================================================================
    // 大作业 A1 · M1：多种光源与面积光软阴影
    //
    // 实验三只处理了 pointLightBuffer，而框架其实已经把三类光源都解析好了
    // （Scene::areaLightBuffer / directionalLightBuffer / spotLightBuffer，由
    //  SceneBuilder::buildBuffer 填充）。M1 的工作就是让渲染器真正用上它们，
    // 并用蒙特卡洛采样把面积光"一个面"变成"一片软阴影"。
    // ============================================================================

    // 面积光每个交点采样的层数：side × side 个样本（2 层 = 4 个采样）
    // 调大可以进一步降低软阴影噪声，代价是阴影光线数量线性增长。
    static constexpr int AREA_LIGHT_SAMPLE_SIDE = 2;

    // 阴影测试：从 origin 沿 dir 走到 tMax，中途命中任何物体即判定被遮挡
    bool RayTracer::occluded(const Vec3& origin, const Vec3& dir, float tMax,
                             size_t& typeCounter, RenderStats& threadStats) {
        if (tMax <= 0.f) return false;
        threadStats.shadowRays++;
        typeCounter++;
        HitRecord record = closestHit(Ray{origin, dir}, RT_EPSILON, tMax, threadStats);
        return static_cast<bool>(record);
    }

    // 单个矩形面积光的直接光照估计
    //
    // 面积光的辐亮度在整个矩形上均匀分布，对面积 A 均匀采样点 p 时 pdf = 1/A。
    // 把"对面积积分"换成"对立体角积分"需要乘上 cosθ_l / r²，于是：
    //
    //     L_o = (1/N) · Σ  f_r(x,ω_o,ω_i) · L_e · cosθ_s · cosθ_l · A / r²
    //
    // 注意：shader->directLight() 内部已经乘过 cosθ_s（见 Shaders.cpp 中
    // Lambertian::directLight），所以这里只补光源侧的几何项，不能重复乘。
    Vec3 RayTracer::sampleAreaLight(const AreaLight& light, const Vec3& hitPoint, const Vec3& normal,
                                    const Vec3& in, const SharedShader& shader,
                                    Random& rnd, RenderStats& threadStats) {
        const Vec3 nCross = glm::cross(light.u, light.v);
        const float areaSize = glm::length(nCross);
        if (areaSize < 1e-8f) return Vec3{0.f};            // 退化的面光源，直接忽略
        const Vec3 lightNormal = nCross / areaSize;        // 面光源法线（单面发光方向）

        const float offset = RT_EPSILON * 8.f;
        const Vec3 shadowOrigin = hitPoint + normal * offset;

        const int side = AREA_LIGHT_SAMPLE_SIDE;
        Vec3 sum{0.f};

        for (int y = 0; y < side; y++) {
            for (int x = 0; x < side; x++) {
                // 分层采样：把 [0,1]² 切成 side×side 个格子，每格内随机取一点。
                // 相比纯随机采样，同样 4 个样本的噪声明显更低。
                const float su = (float(x) + rnd.next()) / float(side);
                const float sv = (float(y) + rnd.next()) / float(side);

                const Vec3 lightPoint = light.position + su * light.u + sv * light.v;
                const Vec3 delta = lightPoint - hitPoint;
                const float distance = glm::length(delta);
                if (distance <= RT_EPSILON) continue;

                const Vec3 L = delta / distance;
                if (glm::dot(normal, L) <= 0.f) continue;   // 光源在表面背面
                // 只朝法线正方向发光：光源背面不亮，避免"双面发光"的假亮
                const float cosLight = -glm::dot(lightNormal, L);
                if (cosLight <= 0.f) continue;

                threadStats.areaSamples++;
                if (occluded(shadowOrigin, L, distance - offset,
                             threadStats.areaShadowRays, threadStats)) continue;

                // 面积 → 立体角的几何因子 cosθ_l · A / r²
                const float geometryFactor = cosLight * areaSize / (distance * distance);
                sum += shader->directLight(in, L, normal) * light.radiance * geometryFactor;
            }
        }

        return sum / float(side * side);
    }

    // 直接光照：四类光源统一在这里处理
    Vec3 RayTracer::directLighting(const Vec3& hitPoint, const Vec3& normal, const Vec3& in,
                                   const SharedShader& shader, Random& rnd, RenderStats& threadStats) {
        // 纯镜面 / 纯透射材质对任何光源的直接响应恒为 0：
        // 跳过可以省下所有面积光采样，正是这些材质在场景里最耗时的部分。
        if (shader->isPureSpecular()) return Vec3{0.f};

        Vec3 color{0.f, 0.f, 0.f};
        const float offset = RT_EPSILON * 8.f;
        const Vec3 shadowOrigin = hitPoint + normal * offset;

        // ---- 1) 点光源：不做到光源的距离衰减（沿用实验三的约定，便于与已有效果对照）----
        for (const auto& light : scene.pointLightBuffer) {
            const Vec3 delta = light.position - hitPoint;
            const float distance = glm::length(delta);
            if (distance <= RT_EPSILON) continue;
            const Vec3 L = delta / distance;
            if (glm::dot(normal, L) <= 0.f) continue;
            if (occluded(shadowOrigin, L, distance - offset,
                         threadStats.pointShadowRays, threadStats)) continue;
            color += shader->directLight(in, L, normal) * light.intensity;
        }

        // ---- 2) 面积光：蒙特卡洛采样，产生软阴影（M1 的核心）----
        for (const auto& light : scene.areaLightBuffer) {
            color += sampleAreaLight(light, hitPoint, normal, in, shader, rnd, threadStats);
        }

        // ---- 3) 平行光：所有光线方向一致，阴影光线射向无穷远 ----
        for (const auto& light : scene.directionalLightBuffer) {
            const float axisLength = glm::length(light.direction);
            if (axisLength < 1e-6f) continue;
            // direction 描述的是光的传播方向，指向光源的方向要取反
            const Vec3 L = -light.direction / axisLength;
            if (glm::dot(normal, L) <= 0.f) continue;
            if (occluded(shadowOrigin, L, RT_INFINITY,
                         threadStats.dirShadowRays, threadStats)) continue;
            color += shader->directLight(in, L, normal) * light.irradiance;
        }

        // ---- 4) 聚光灯：点光源 + 锥形衰减（hotSpot 内全亮，向外平滑过渡到 fallout）----
        for (const auto& light : scene.spotLightBuffer) {
            const Vec3 delta = light.position - hitPoint;
            const float distance = glm::length(delta);
            if (distance <= RT_EPSILON) continue;
            const Vec3 L = delta / distance;
            if (glm::dot(normal, L) <= 0.f) continue;

            const float axisLength = glm::length(light.direction);
            if (axisLength < 1e-6f) continue;
            const Vec3 axis = light.direction / axisLength;   // 光锥轴线（传播方向）
            // 夹角：从光源指向交点（-L）与轴线的夹角
            const float cosAngle = NRenderer::clamp(glm::dot(-L, axis), 1.f, -1.f);
            const float angle = acosf(cosAngle);

            const float hotSpot = light.hotSpot;
            const float fallout = light.fallout;
            if (fallout <= hotSpot) {
                if (angle > hotSpot) continue;               // 参数异常时退化成硬边光锥
            }
            else if (angle >= fallout) continue;

            float falloff = 1.f;
            if (fallout > hotSpot && angle > hotSpot) {
                const float t = (angle - hotSpot) / (fallout - hotSpot);
                falloff = 1.f - t * t * (3.f - 2.f * t);     // 1 - smoothstep，边缘过渡更自然
            }

            if (occluded(shadowOrigin, L, distance - offset,
                         threadStats.spotShadowRays, threadStats)) continue;
            color += shader->directLight(in, L, normal) * light.intensity * falloff;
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
                 + " 个, 点光源 " + formatNumber(scene.pointLightBuffer.size())
                 + " 个, 面积光 " + formatNumber(scene.areaLightBuffer.size())
                 + " 个, 平行光 " + formatNumber(scene.directionalLightBuffer.size())
                 + " 个, 聚光灯 " + formatNumber(scene.spotLightBuffer.size()) + " 个");

        // M1：光源采样的工作量分布（面积光每条直接光照要打 AREA_LIGHT_SAMPLE_SIDE² 条阴影光线）
        if (!scene.areaLightBuffer.empty()) {
            logger.log("[RayTracing] 光源采样: 面积光每交点 " + to_string(AREA_LIGHT_SAMPLE_SIDE * AREA_LIGHT_SAMPLE_SIDE)
                     + " 个样本, 累计采样 " + formatNumber(stats.areaSamples) + " 次"
                     + ", 阴影光线 点 " + formatNumber(stats.pointShadowRays)
                     + " / 面积 " + formatNumber(stats.areaShadowRays)
                     + " / 平行 " + formatNumber(stats.dirShadowRays)
                     + " / 聚光 " + formatNumber(stats.spotShadowRays) + " 条");
        }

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

        if (envMap.valid()) {
            logger.log("[RayTracing] 环境贴图: 背景命中 " + formatNumber(stats.envMissRays)
                     + " 次, 漫反射环境光着色 " + formatNumber(stats.envDiffuse) + " 次");
        }

        // 大作业 A1 · M3：GGX 材质走的是"BRDF 重要性采样 + 递归"，
        // 这个计数能直接说明蒙特卡洛估计器在跑（也便于对比不同 spp 的图）。
        if (stats.ggxBsdfRays > 0) {
            logger.log("[RayTracing] GGX: 按 BRDF 重要性采样 " + formatNumber(stats.ggxBsdfRays)
                     + " 条递归光线, 每像素采样 " + to_string(samples) + " 次");
        }

        if (useAccel && !kdTree.empty()) {
            logger.log("[RayTracing] KD-Tree 遍历: 节点访问 " + formatNumber(stats.nodeVisits)
                     + " 次, 包围盒测试 " + formatNumber(stats.boxTests) + " 次");
        }
    }
}
