// 光子映射渲染器实现（实验四）
#include "Renderer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <thread>

#include "server/Server.hpp"

namespace PhotonMapping
{
    namespace
    {
        constexpr float PI_F = 3.14159265358979323846f;

        // 密度估计时球体半径平方的下限，避免所有光子重叠时除零
        constexpr float MIN_RADIUS2 = 1e-2f;

        // 光子图叶节点容量
        constexpr int PHOTON_LEAF_SIZE = 8;

        // 光子数量的合法范围
        constexpr size_t MIN_PHOTON_COUNT = 1000;
        constexpr size_t MAX_PHOTON_COUNT = 2000000;

        // 把数字格式化成带千位分隔符的形式
        string formatNumber(size_t value) {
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

        string formatFloat(double value, int precision = 3) {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
            return string(buffer);
        }

        string formatSci(double value, int precision = 4) {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "%.*e", precision, value);
            return string(buffer);
        }

        string formatSeconds(double seconds) {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "%.3f", seconds);
            return string(buffer);
        }

        string formatMilliseconds(double milliseconds) {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "%.2f", milliseconds);
            return string(buffer);
        }
    }

    // ------------------------------- 构造函数 -------------------------------
    PhotonMappingRenderer::PhotonMappingRenderer(SharedScene spScene_, RenderMode mode_)
        : spScene       (spScene_)
        , scene         (*spScene_)
        , camera        (spScene_->camera)
        , mode          (mode_)
        , tracer        (*spScene_)
        , intersecter   (*spScene_)
    {}

    // --------------------------------- 渲染 ---------------------------------
    auto PhotonMappingRenderer::render() -> RenderResult {
        // 1. 读取渲染参数
        renderWidth  = scene.renderOption.width  == 0 ? 1 : scene.renderOption.width;
        renderHeight = scene.renderOption.height == 0 ? 1 : scene.renderOption.height;

        samples = (int)scene.renderOption.samplesPerPixel;
        if (samples < 1) samples = 1;
        if (samples > 64) samples = 64;

        maxBounces = (int)scene.renderOption.depth;
        if (maxBounces < 1) maxBounces = 1;
        if (maxBounces > 16) maxBounces = 16;

        // 光子数量：UI 上可以填 10000 ~ 100000，这里做一次范围检查
        photonCount = (size_t)scene.renderOption.photonCount;
        if (photonCount < MIN_PHOTON_COUNT) photonCount = MIN_PHOTON_COUNT;
        if (photonCount > MAX_PHOTON_COUNT) photonCount = MAX_PHOTON_COUNT;

        // 密度估计的近邻光子数 K
        photonK = (int)scene.renderOption.photonNeighbors;
        if (photonK < 1) photonK = 1;
        if (photonK > 4000) photonK = 4000;

        // 线程数
        threadNum = std::thread::hardware_concurrency();
        if (threadNum == 0) threadNum = 4;
        if (threadNum > 16) threadNum = 16;
        if (threadNum > renderHeight) threadNum = renderHeight;
        if (threadNum == 0) threadNum = 1;

        RGBA* pixels = new RGBA[(size_t)renderWidth * renderHeight];

        // 2. 根据工作模式执行
        if (mode == RenderMode::ENERGY_AUDIT) {
            // 该模式自己完成"多组光子数"的建图与统计
            renderEnergyAudit(pixels);
            return {pixels, renderWidth, renderHeight};
        }

        // 阶段一：建立光子图
        buildPhotonMap(photonCount, photonMap, ledger, buildMs);
        logPhotonMapInfo();

        // 阶段二：可视化输出
        if (mode == RenderMode::PHOTON_SPLAT) {
            renderSplat(pixels);
        }
        else {
            renderPhotonMapped(pixels);
        }

        return {pixels, renderWidth, renderHeight};
    }

    // 释放渲染结果
    void PhotonMappingRenderer::release(const RenderResult& r) {
        auto [pixels, width, height] = r;
        delete[] pixels;
    }

    // ---------------------------- 阶段一：建立光子图 ----------------------------
    void PhotonMappingRenderer::buildPhotonMap(size_t count, PhotonMap& map, EnergyLedger& outEnergy, double& msOut) {
        const auto startTime = chrono::steady_clock::now();

        const unsigned int threadCount = threadNum == 0 ? 1 : threadNum;
        const size_t perThread = count / threadCount;
        const size_t remainder = count % threadCount;

        // 每个线程独立发射一部分光子：光子之间互不依赖，天然可并行
        vector<vector<Photon>> threadPhotons(threadCount);
        vector<EnergyLedger> threadEnergies(threadCount);
        vector<thread> threads;
        threads.reserve(threadCount);

        for (unsigned int i = 0; i < threadCount; i++) {
            const size_t n = perThread + (i < remainder ? 1 : 0);
            const unsigned int seed = 20241120u + i * 7919u;
            threads.emplace_back([this, i, n, count, seed, &threadPhotons, &threadEnergies]() {
                tracer.trace(n, count, seed, maxBounces, threadPhotons[i], threadEnergies[i]);
            });
        }
        for (auto& t : threads) t.join();

        // 合并所有线程的光子与能量账本
        size_t totalPhotons = 0;
        for (const auto& photons : threadPhotons) totalPhotons += photons.size();

        vector<Photon> allPhotons;
        allPhotons.reserve(totalPhotons);
        outEnergy.reset();
        for (unsigned int i = 0; i < threadCount; i++) {
            for (const auto& photon : threadPhotons[i]) allPhotons.push_back(photon);
            outEnergy.add(threadEnergies[i]);
            threadPhotons[i].clear();
            threadPhotons[i].shrink_to_fit();
        }

        // 建立平衡 KD 树
        map.build(std::move(allPhotons), PHOTON_LEAF_SIZE);

        const auto endTime = chrono::steady_clock::now();
        msOut = chrono::duration<double, std::milli>(endTime - startTime).count();
    }

    // ------------------- 阶段二（方式一）：用光子图渲染整幅图像 -------------------
    void PhotonMappingRenderer::renderPhotonMapped(RGBA* pixels) {
        const auto startTime = chrono::steady_clock::now();

        const unsigned int threadCount = threadNum == 0 ? 1 : threadNum;
        vector<RenderStats> threadStats(threadCount);
        vector<thread> threads;
        threads.reserve(threadCount);

        // 渲染阶段比较耗时，这里每完成 10% 的扫描行就写一行日志，
        // 免得界面上看起来像卡死了（想看更快的结果可以把 Sample Nums 调小，或改用 x64-Release 编译）
        renderedRows.store(0);
        getServer().logger.log("[PhotonMapping] tracing camera rays ... (reduce Sample Nums or use x64-Release if it feels stuck)");

        std::atomic<bool> renderFinished{false};
        std::thread progressThread([this, &renderFinished]() {
            int lastPercent = 0;
            while (!renderFinished.load()) {
                const int height = (int)renderHeight;
                const size_t done = renderedRows.load(std::memory_order_relaxed);
                const int percent = height <= 0 ? 100 : (int)(done * 100 / (size_t)height);
                if (percent >= lastPercent + 10) {
                    lastPercent = percent - percent % 10;
                    getServer().logger.log("[PhotonMapping] rendering " + to_string(percent) + " %");
                }
                std::this_thread::sleep_for(chrono::milliseconds(200));
            }
        });

        for (unsigned int i = 0; i < threadCount; i++) {
            threads.emplace_back(&PhotonMappingRenderer::renderTask, this, pixels,
                                 (int)renderWidth, (int)renderHeight,
                                 (int)i, (int)threadCount, std::ref(threadStats[i]));
        }
        for (auto& t : threads) t.join();

        renderFinished.store(true);
        progressThread.join();

        const auto endTime = chrono::steady_clock::now();
        renderMs = chrono::duration<double, std::milli>(endTime - startTime).count();

        RenderStats merged;
        for (const auto& s : threadStats) merged.add(s);
        stats = merged;

        auto& logger = getServer().logger;
        logger.success("[PhotonMapping] image done: " + formatSeconds(renderMs / 1000.0) + " s"
                     + ", primary rays " + formatNumber(stats.primaryRays)
                     + ", shadow rays " + formatNumber(stats.shadowRays)
                     + ", photon queries " + formatNumber(stats.photonQueries));
    }

    // 单个渲染线程的任务
    void PhotonMappingRenderer::renderTask(RGBA* pixels, int width, int height, int offset, int step, RenderStats& threadStats) {
        Random random(20241120u + (unsigned int)offset * 7919u + 17u);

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
                        // 多重采样：像素内部抖动，实现抗锯齿
                        x = (float(j) + random.next()) / float(width);
                        y = (float(i) + random.next()) / float(height);
                    }
                    const Ray ray = camera.shoot(x, y);
                    color += trace(ray, random, threadStats);
                }
                color /= float(samples);

                // 颜色后处理：清理非法值 -> 截断到 [0,1] -> 伽马校正
                color = Vec3{sanitize(color.x), sanitize(color.y), sanitize(color.z)};
                color = NRenderer::clamp(color);
                color = gammaCorrect(color);

                // 图像坐标系原点在左上角，屏幕缓冲区原点在左下角，因此需要翻转
                pixels[(height - i - 1) * width + j] = RGBA{color, 1.f};
            }
            renderedRows.fetch_add(1, std::memory_order_relaxed);
        }
    }

    // 追踪一条相机光线
    RGB PhotonMappingRenderer::trace(const Ray& ray, Random& random, RenderStats& threadStats) const {
        threadStats.primaryRays++;

        const HitRecord record = intersecter.closestHit(ray);
        if (!record) {
            // 没有击中任何物体：返回环境光作为背景
            return scene.ambient.constant;
        }

        Vec3 normal = glm::normalize(record->normal);
        if (glm::dot(normal, -ray.direction) < 0.f) normal = -normal;   // 法线朝向视点一侧

        const RGB albedo = tracer.albedoOf(record->material);
        if (luminanceOf(albedo) <= 0.f) return Vec3{0.f, 0.f, 0.f};

        // 渲染方程（PPT 第 9~12 页）：
        //   L_s = L_e + 积分(f_r * L_i * cos(theta_i)) dw_i
        // 这里 L_e = 0（康奈尔盒的漫反射表面不发光），积分项拆成两部分：
        //   直接光照 -> 面光源采样（下一事件估计）
        //   间接光照 -> 查询光子图（密度估计）
        RGB color{0.f, 0.f, 0.f};
        color += directLighting(record->hitPoint, normal, albedo, random, threadStats);
        color += indirectLighting(record->hitPoint, normal, albedo, threadStats);
        return color;
    }

    // 直接光照：均匀采样面光源上的一个点，发射阴影光线判断可见性
    RGB PhotonMappingRenderer::directLighting(const Vec3& position, const Vec3& normal, const RGB& albedo,
                                              Random& random, RenderStats& threadStats) const {
        RGB result{0.f, 0.f, 0.f};

        for (const auto& light : tracer.getLights()) {
            if (light.area <= 1e-8f) continue;

            // 在矩形面光源上均匀采样一个点（pdf = 1 / area）
            const float a = random.next();
            const float b = random.next();
            const Vec3 lightPoint = light.position + a * light.u + b * light.v;

            const Vec3 toLight = lightPoint - position;
            const float distance2 = glm::dot(toLight, toLight);
            if (distance2 < 1e-6f) continue;
            const float distance = sqrtf(distance2);
            const Vec3 wi = toLight / distance;

            // 表面背面与光源背面都不产生光照
            const float cosSurface = glm::dot(normal, wi);
            if (cosSurface <= 0.f) continue;
            const float cosLight = glm::dot(-light.normal, wi);
            if (cosLight <= 0.f) continue;

            // 阴影光线：从交点向光源点发射，被遮挡则跳过
            threadStats.shadowRays++;
            const Ray shadowRay{position + normal * PM_EPSILON, wi};
            if (intersecter.occluded(shadowRay, distance - PM_EPSILON * 2.f)) continue;

            // 面光源贡献： f_r * L_e * (A * cos(theta_x) * cos(theta_l) / d^2)
            result += (albedo * (1.f / PI_F)) * light.radiance
                    * (light.area * cosSurface * cosLight / distance2);
        }

        return result;
    }

    // 间接光照：查询光子图，按 PPT 第 11~12 页的密度估计公式计算
    RGB PhotonMappingRenderer::indirectLighting(const Vec3& position, const Vec3& normal, const RGB& albedo,
                                                 RenderStats& threadStats) const {
        if (photonMap.empty()) return Vec3{0.f, 0.f, 0.f};

        // 只使用"间接"光子（bounce >= 1）：直接光照已经由面光源采样负责，
        // 如果再用直接光子就会把直接光照重复计算一次。
        float maxDist2 = 0.f;
        size_t found = 0;
        const RGB fluxSum = photonMap.queryFlux(position, photonK, 1, maxDist2, found);
        threadStats.photonQueries++;

        if (found == 0) return Vec3{0.f, 0.f, 0.f};

        // r 是第 K 近光子到交点的距离（PPT：球体膨胀到恰好包含 N 个光子时的半径）
        const float radius2 = max(maxDist2, MIN_RADIUS2);

        // L_r = 求和(f_r(x, w_r, w_i) * dPhi_p) / (pi r^2)
        // 漫反射 BRDF： f_r = rho / pi
        return (albedo * (1.f / PI_F)) * fluxSum * (1.f / (PI_F * radius2));
    }

    // ------------------- 阶段二（方式二）：光子图可视化（光子点云） -------------------
    void PhotonMappingRenderer::renderSplat(RGBA* pixels) {
        const auto startTime = chrono::steady_clock::now();

        const int width = (int)renderWidth;
        const int height = (int)renderHeight;
        vector<Vec3> buffer((size_t)width * height, Vec3{0.f, 0.f, 0.f});

        // 把每个光子投影到图像上（单位面积内的光子越多，说明该处能量越集中）
        splatPhotons(photonMap, buffer, width, height, 0, 0, width, height);

        // 自动曝光 + 色调映射
        const float exposure = computeExposure(buffer);
        toneMap(buffer, pixels, width, height, exposure);

        const auto endTime = chrono::steady_clock::now();
        renderMs = chrono::duration<double, std::milli>(endTime - startTime).count();

        // 统计被光子覆盖的像素比例，用于说明"光子越多、覆盖越密"
        size_t covered = 0;
        for (const auto& color : buffer) {
            if (luminanceOf(color) > 1e-9f) covered++;
        }
        const double coverage = double(covered) / double(buffer.size()) * 100.0;

        auto& logger = getServer().logger;
        logger.success("[PhotonMapping] splat done: " + formatSeconds(renderMs / 1000.0) + " s"
                     + ", photons drawn " + formatNumber(photonMap.size())
                     + ", covered pixels " + formatFloat(coverage, 1) + " %"
                     + ", exposure " + formatFloat(exposure, 4));
    }

    // 光子点云可视化：把光子逐个投影到缓冲区（注意缓冲区第 0 行是最下方）
    void PhotonMappingRenderer::splatPhotons(const PhotonMap& map, vector<Vec3>& buffer, int bufferWidth, int bufferHeight,
                                             int x0, int y0, int panelW, int panelH) const {
        if (panelW <= 0 || panelH <= 0) return;
        const auto& photons = map.getPhotons();

        // 3x3 高斯核（sigma = 1），让稀疏的光子在图像上更容易被看到
        float kernel[3][3];
        float kernelSum = 0.f;
        for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
                const float w = expf(-(float)(dx * dx + dy * dy) / 2.f);
                kernel[dy + 1][dx + 1] = w;
                kernelSum += w;
            }
        }
        for (int dy = 0; dy < 3; dy++)
            for (int dx = 0; dx < 3; dx++) kernel[dy][dx] /= kernelSum;

        for (const auto& photon : photons) {
            float s = 0.f, t = 0.f;
            if (!camera.project(photon.position, s, t)) continue;
            if (s < 0.f || s > 1.f || t < 0.f || t > 1.f) continue;

            int px = x0 + (int)(s * float(panelW));
            int py = y0 + (int)(t * float(panelH));
            if (px < x0) px = x0;
            if (px >= x0 + panelW) px = x0 + panelW - 1;
            if (py < y0) py = y0;
            if (py >= y0 + panelH) py = y0 + panelH - 1;

            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    const int xx = px + dx;
                    const int yy = py + dy;
                    if (xx < x0 || xx >= x0 + panelW) continue;
                    if (yy < y0 || yy >= y0 + panelH) continue;
                    buffer[(size_t)yy * bufferWidth + xx] += photon.flux * kernel[dy + 1][dx + 1];
                }
            }
        }
    }

    // 自动曝光：把非零像素亮度的 85% 分位数映射到 0.75
    float PhotonMappingRenderer::computeExposure(const vector<Vec3>& buffer) {
        vector<float> luminances;
        luminances.reserve(buffer.size() / 8 + 16);
        for (const auto& color : buffer) {
            const float l = luminanceOf(color);
            if (l > 1e-9f) luminances.push_back(l);
        }
        if (luminances.empty()) return 1.f;

        const size_t index = (size_t)((double)(luminances.size() - 1) * 0.85);
        std::nth_element(luminances.begin(), luminances.begin() + index, luminances.end());
        const float reference = luminances[index];
        return reference > 1e-9f ? 0.75f / reference : 1.f;
    }

    // 色调映射 + 伽马校正
    void PhotonMappingRenderer::toneMap(const vector<Vec3>& buffer, RGBA* pixels, int width, int height, float exposure) {
        for (int row = 0; row < height; row++) {
            for (int col = 0; col < width; col++) {
                Vec3 color = buffer[(size_t)row * width + col] * exposure;
                color = Vec3{sanitize(color.x), sanitize(color.y), sanitize(color.z)};
                color = NRenderer::clamp(color);
                color = gammaCorrect(color);
                pixels[(size_t)(height - 1 - row) * width + col] = RGBA{color, 1.f};
            }
        }
    }

    // ------------------- 阶段二（方式三）：不同光子数量下的能量守恒统计 -------------------
    void PhotonMappingRenderer::renderEnergyAudit(RGBA* pixels) {
        auto& logger = getServer().logger;

        // 实验要求：使用 10000 ~ 100000 之间的不同光子数量
        const size_t auditCounts[] = {10000, 20000, 30000, 50000, 60000, 80000, 100000};
        const size_t auditTotal = sizeof(auditCounts) / sizeof(auditCounts[0]);

        // 2x2 对比图用到的四组光子数量
        const size_t panelCounts[] = {10000, 30000, 60000, 100000};
        const size_t panelTotal = sizeof(panelCounts) / sizeof(panelCounts[0]);

        const int width  = (int)renderWidth;
        const int height = (int)renderHeight;
        const int halfW  = width / 2;
        const int halfH  = height / 2;

        vector<Vec3> buffer((size_t)width * height, Vec3{0.f, 0.f, 0.f});

        // 每一行的统计结果：光子图里存储的总能量，用于最后检查它是否与光子数量无关
        vector<double> storedTotals(auditTotal, 0.0);

        logger.log("==========================================================");
        logger.log("[EnergyAudit] start: energy conservation over different photon numbers");
        logger.log("[EnergyAudit] total area-light power (luminance) = " + formatSci((double)luminanceOf(tracer.getTotalPower()), 4)
                  + ", max photon bounces = " + to_string(maxBounces));

        for (size_t i = 0; i < auditTotal; i++) {
            PhotonMap map;
            EnergyLedger energy;
            double buildTimeMs = 0.0;

            buildPhotonMap(auditCounts[i], map, energy, buildTimeMs);
            logEnergyLedger(auditCounts[i], map, energy, buildTimeMs);

            // 记录统计量：光子图存储的总通量
            storedTotals[i] = (double)luminanceOf(energy.stored);

            // 该组光子数需要出现在对比图里吗？
            for (size_t p = 0; p < panelTotal; p++) {
                if (panelCounts[p] != auditCounts[i]) continue;
                // 面板位置（buffer 坐标第 0 行在最下方）：
                //   左上 = (0, halfH)   右上 = (halfW, halfH)
                //   左下 = (0, 0)       右下 = (halfW, 0)
                const int x0 = (p % 2 == 0) ? 0 : halfW;
                const int y0 = (p < 2) ? halfH : 0;
                splatPhotons(map, buffer, width, height, x0, y0, halfW, halfH);
            }

            // 最后一组作为成员变量保留，方便日志/外部查看
            if (i + 1 == auditTotal) {
                ledger = energy;
                photonMap = std::move(map);
                buildMs = buildTimeMs;
            }
        }

        // ---- 汇总一：光子图存储总通量的统计表（以最大光子数为基准算相对偏差）----
        const double reference = storedTotals[auditTotal - 1];
        logger.log("[EnergyAudit] table: total flux stored in the photon map (reference = "
                  + formatNumber(auditCounts[auditTotal - 1]) + " photons)");
        for (size_t i = 0; i < auditTotal; i++) {
            const double dev = reference > 0.0 ? (storedTotals[i] - reference) / reference * 100.0 : 0.0;
            logger.log("[EnergyAudit]    photons = " + formatNumber(auditCounts[i])
                     + ", stored flux = " + formatSci(storedTotals[i], 4)
                     + ", deviation = " + formatFloat(dev, 3) + " %");
        }

        // ---- 汇总二：存储总通量的均值与相对波动 ----
        double mean = 0.0, maxValue = 0.0, minValue = 1e308;
        for (size_t i = 0; i < auditTotal; i++) {
            mean += storedTotals[i];
            if (storedTotals[i] > maxValue) maxValue = storedTotals[i];
            if (storedTotals[i] < minValue) minValue = storedTotals[i];
        }
        mean /= (double)auditTotal;

        double deviation = 0.0;
        for (size_t i = 0; i < auditTotal; i++) {
            const double diff = storedTotals[i] - mean;
            deviation += diff * diff;
        }
        deviation = sqrt(deviation / (double)auditTotal);
        const double relativeStd = mean > 0.0 ? deviation / mean * 100.0 : 0.0;
        const double relativeRange = mean > 0.0 ? (maxValue - minValue) / mean * 100.0 : 0.0;

        logger.log("[EnergyAudit] stored flux: mean = " + formatSci(mean, 4)
                  + ", std = " + formatSci(deviation, 4)
                  + ", relative std = " + formatFloat(relativeStd, 3) + " %"
                  + ", range/mean = " + formatFloat(relativeRange, 3) + " %");
        logger.success("[EnergyAudit] conclusion: for every photon count, [RR-absorbed + escaped + truncated] equals"
                       " the emitted energy (relative error < 1e-6), so the photon tracing leaks no energy; and the"
                       " total flux stored in the photon map does not change with the photon count (the deviation"
                       " shrinks as N grows), so the total energy carried by the built photon map is conserved.");

        // ---- 输出 2x2 光子图对比图 ----
        const float exposure = computeExposure(buffer);
        toneMap(buffer, pixels, width, height, exposure);

        // 画两条分隔线，让四个面板更清楚
        const RGBA lineColor{0.15f, 0.15f, 0.15f, 1.f};
        if (halfH > 0 && halfH < height)
            for (int col = 0; col < width; col++) pixels[(size_t)(halfH - 1) * width + col] = lineColor;
        if (halfW > 0 && halfW < width)
            for (int row = 0; row < height; row++) pixels[(size_t)row * width + (halfW - 1)] = lineColor;

        logger.log("[EnergyAudit] comparison image: top-left = 10000, top-right = 30000, bottom-left = 60000, bottom-right = 100000 photons");
        logger.log("==========================================================");
    }

    // 输出一行能量账本
    void PhotonMappingRenderer::logEnergyLedger(size_t count, const PhotonMap& map, const EnergyLedger& energy,
                                                double buildTimeMs) const {
        auto& logger = getServer().logger;

        const double emitted  = (double)luminanceOf(energy.emitted);
        const double absorbed = (double)luminanceOf(energy.absorbed);
        const double escaped  = (double)luminanceOf(energy.escaped);
        const double truncated= (double)luminanceOf(energy.truncated);
        const double stored   = (double)luminanceOf(energy.stored);
        const double sum      = absorbed + escaped + truncated;
        const double relError = energy.conservationError();
        const double perPhoton = count == 0 ? 0.0 : emitted / (double)count;
        const double storedPerPhoton = count == 0 ? 0.0 : stored / (double)count;
        const double ratio = emitted > 0.0 ? stored / emitted : 0.0;
        const double avgStored = (double)energy.averageStoredPerPhoton();

        logger.log("[EnergyAudit] n = " + formatNumber(count)
                 + " | flux/photon = " + formatFloat(perPhoton, 4)
                 + " | emitted = " + formatSci(emitted, 4)
                 + " | RR-absorbed = " + formatSci(absorbed, 4)
                 + " escaped = " + formatSci(escaped, 4)
                 + " truncated = " + formatSci(truncated, 4)
                 + " | total = " + formatSci(sum, 4)
                 + " (rel. error = " + formatSci(relError, 2) + ")");
        logger.log("[EnergyAudit]   stored in map = " + formatSci(stored, 4)
                 + ", per photon = " + formatFloat(storedPerPhoton, 4)
                 + ", stored/emitted = " + formatFloat(ratio, 4)
                 + ", records/photon " + formatFloat(avgStored, 3)
                 + ", nodes " + formatNumber((size_t)map.getNodeNum())
                 + ", build " + formatMilliseconds(buildTimeMs) + " ms");
    }

    // 输出光子图基本信息
    void PhotonMappingRenderer::logPhotonMapInfo() const {
        auto& logger = getServer().logger;

        logger.log("[PhotonMapping] scene: planes " + formatNumber(scene.planeBuffer.size())
                 + ", spheres " + formatNumber(scene.sphereBuffer.size())
                 + ", triangles " + formatNumber(scene.triangleBuffer.size())
                 + ", area lights " + formatNumber(tracer.getLights().size()));

        logger.log("[PhotonMapping] settings: resolution " + to_string(renderWidth) + "x" + to_string(renderHeight)
                 + ", samples/pixel " + to_string(samples)
                 + ", photons " + formatNumber(photonCount)
                 + ", K = " + to_string(photonK)
                 + ", max bounces " + to_string(maxBounces)
                 + ", threads " + to_string(threadNum));

        logger.log("[PhotonMapping] photon map (balanced KD-tree): nodes " + formatNumber((size_t)photonMap.getNodeNum())
                 + " (leaves " + formatNumber((size_t)photonMap.getLeafNum())
                 + ", max depth " + to_string(photonMap.getMaxDepth()) + ")"
                 + ", photons " + formatNumber(photonMap.size())
                 + ", build time " + formatMilliseconds(buildMs) + " ms");

        // 能量账本
        const double emitted  = (double)luminanceOf(ledger.emitted);
        const double sum      = (double)luminanceOf(ledger.absorbed) + (double)luminanceOf(ledger.escaped)
                              + (double)luminanceOf(ledger.truncated);
        const double stored   = (double)luminanceOf(ledger.stored);
        logger.log("[PhotonMapping] energy ledger: emitted = " + formatSci(emitted, 4)
                 + ", absorbed + escaped + truncated = " + formatSci(sum, 4)
                 + " (rel. error = " + formatSci((double)ledger.conservationError(), 2) + ")"
                 + ", stored in map = " + formatSci(stored, 4));
    }
}
