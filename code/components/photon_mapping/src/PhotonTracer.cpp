// 光子追踪（建图阶段）实现（实验四）
#include "PhotonTracer.hpp"

#include <algorithm>
#include <cmath>

namespace PhotonMapping
{
    namespace
    {
        constexpr float PI_F = 3.14159265358979323846f;
    }

    // 构造函数：预处理面光源与材质反照率
    PhotonTracer::PhotonTracer(const Scene& scene_, bool)
        : scene        (scene_)
        , intersecter  (scene_)
    {
        // 1. 面光源预处理：面积、功率、朝向、选择概率
        lights.clear();
        totalPower = Vec3{0.f, 0.f, 0.f};
        for (const auto& light : scene.areaLightBuffer) {
            AreaLightInfo info;
            info.position = light.position;
            info.u        = light.u;
            info.v        = light.v;
            info.radiance = light.radiance;

            const Vec3 crossUV = glm::cross(light.u, light.v);
            const float areaLength = glm::length(crossUV);
            info.area   = areaLength;
            info.normal = areaLength > 1e-8f ? crossUV / areaLength : Vec3{0.f, 1.f, 0.f};

            // 朗伯面光源的辐射功率：Phi = L * A * PI
            info.power = light.radiance * (info.area * PI_F);
            totalPower += info.power;
            lights.push_back(info);
        }

        // 2. 按功率比例计算每个光源被选中的概率
        const float totalLum = luminanceOf(totalPower);
        for (auto& info : lights) {
            info.prob = totalLum > 0.f ? luminanceOf(info.power) / totalLum : 0.f;
        }
        if (!lights.empty() && totalLum <= 0.f) {
            // 光源功率异常，退化成等概率选择
            for (auto& info : lights) info.prob = 1.f / float(lights.size());
        }

        // 3. 每个材质的漫反射反照率
        materialAlbedo.clear();
        materialAlbedo.reserve(scene.materials.size());
        for (const auto& material : scene.materials) {
            // getProperty 不是 const 成员函数，这里复制一份材质再取属性
            Material copy = material;
            materialAlbedo.push_back(extractAlbedo(copy));
        }
    }

    // 从材质中取出漫反射颜色
    RGB PhotonTracer::extractAlbedo(Material& material) {
        auto color = material.getProperty<Property::Wrapper::RGBType>("diffuseColor");
        if (color) return (*color).value;
        // 没有漫反射颜色时按中性灰处理
        return Vec3{0.725f, 0.71f, 0.68f};
    }

    RGB PhotonTracer::albedoOf(Handle material) const {
        if (!material.valid()) return Vec3{0.f, 0.f, 0.f};
        const size_t index = material.index();
        if (index >= materialAlbedo.size()) return Vec3{0.f, 0.f, 0.f};
        return materialAlbedo[index];
    }

    RGB PhotonTracer::albedoOf(const HitRecord& record) const {
        if (!record) return Vec3{0.f, 0.f, 0.f};
        return albedoOf(record->material);
    }

    // 发射并追踪 count 个光子
    //
    // 这里同时维护两个通量：
    //   powerEstimator：写入光子图的通量。经过俄罗斯轮盘赌时按 1/q 补偿，
    //                   它的期望值等于真实的反射通量（无偏估计）。
    //   powerPhysical ：能量账本使用的真实通量。每次击中表面时按 (1 - albedo)
    //                   记录被吸收的部分、按 albedo 记录被反射的部分，
    //                   因此"吸收 + 逃逸 + 截断"严格等于发射的总能量。
    void PhotonTracer::trace(size_t count, size_t totalPhotonCount, unsigned int seed, int maxBounces,
                             vector<Photon>& photons, EnergyLedger& ledger) const {
        if (lights.empty() || count == 0) return;
        if (totalPhotonCount < count) totalPhotonCount = count;

        Random random(seed);
        photons.reserve(photons.size() + count * 2);

        // 每个光子携带的通量 = 光源总功率 / 光子总数
        // （多光源时按被选中的概率再归一化，保证能量期望不变）
        const float totalPhotons = float(totalPhotonCount);

        for (size_t i = 0; i < count; i++) {
            // ---- 1. 按功率比例选择一个光源 ----
            const float pick = random.next();
            size_t lightIndex = lights.size() - 1;
            float accumulate = 0.f;
            for (size_t k = 0; k < lights.size(); k++) {
                accumulate += lights[k].prob;
                if (pick <= accumulate) {
                    lightIndex = k;
                    break;
                }
            }
            const AreaLightInfo& light = lights[lightIndex];
            if (light.area <= 1e-8f || light.prob <= 0.f) continue;

            // ---- 2. 在光源矩形上均匀采样一个点 ----
            const float a = random.next();
            const float b = random.next();
            const Vec3 emitPosition = light.position + a * light.u + b * light.v;

            // ---- 3. 余弦加权采样发射方向（漫反射光源的重要性采样） ----
            const Onb onb{light.normal};
            const Vec3 localDir = cosineSampleHemisphere(random.next(), random.next());
            const Vec3 emitDirection = onb.local(localDir);

            // ---- 4. 光子携带的通量 ----
            // 均匀采样光源表面 + 余弦加权采样方向，恰好与朗伯光源的辐射分布一致，
            // 因此每个光子携带相同功率：Phi_p = power / (N * prob)
            const Vec3 flux = light.power / (totalPhotons * light.prob);
            ledger.emitted += EnergyAccum(flux);
            ledger.photonCount++;

            // ---- 5. 在场景中反复弹射，直到被吸收 / 逃逸 / 弹射次数用尽 ----
            Vec3 powerEstimator = flux;
            Vec3 powerPhysical  = flux;
            Vec3 origin = emitPosition + light.normal * PM_EPSILON;
            Vec3 direction = emitDirection;
            int bounce = 0;

            while (true) {
                const Ray ray{origin, direction};
                const HitRecord record = intersecter.closestHit(ray);

                // 没有击中任何物体：光子穿过康奈尔盒的开口逃逸出去
                if (!record) {
                    ledger.escaped += EnergyAccum(powerPhysical);
                    ledger.escapedCount++;
                    break;
                }

                // 交点处法线统一翻转到光子入射的一侧
                Vec3 normal = glm::normalize(record->normal);
                if (glm::dot(normal, -ray.direction) < 0.f) normal = -normal;

                const RGB albedo = albedoOf(record);
                const float maxAlbedo = max(albedo.r, max(albedo.g, albedo.b));

                // 纯黑表面直接吸收
                if (maxAlbedo < 1e-4f) {
                    ledger.absorbed += EnergyAccum(powerPhysical);
                    ledger.absorbedCount++;
                    break;
                }

                // ---- 6. 漫反射表面：把光子记录进光子图 ----
                Photon photon;
                photon.position = record->hitPoint;
                photon.normal   = normal;
                photon.flux     = powerEstimator;
                photon.bounce   = bounce;
                photons.push_back(photon);
                ledger.stored += EnergyAccum(powerEstimator);
                ledger.storedCount++;

                // ---- 7. 能量账本：表面吸收 (1 - albedo)，反射 albedo ----
                ledger.absorbed += EnergyAccum((Vec3{1.f, 1.f, 1.f} - albedo) * powerPhysical);
                powerPhysical = albedo * powerPhysical;

                // 弹射次数用尽：剩下的能量记为"截断"
                if (bounce >= maxBounces) {
                    ledger.truncated += EnergyAccum(powerPhysical);
                    ledger.truncatedCount++;
                    break;
                }

                // ---- 8. 俄罗斯轮盘赌：以 q 的概率继续存活，否则被表面吸收 ----
                const float q = NRenderer::clamp(maxAlbedo, RR_MAX, RR_MIN);
                if (random.next() >= q) {
                    // 判定为吸收：剩余能量全部计入吸收
                    ledger.absorbed += EnergyAccum(powerPhysical);
                    ledger.absorbedCount++;
                    break;
                }

                // 存活下来的光子按 1/q 补偿，保证写入光子图的通量期望不变（无偏）
                powerEstimator *= albedo / q;

                // ---- 9. 按漫反射 BRDF 采样新的反射方向 ----
                const Onb reflectOnb{normal};
                direction = reflectOnb.local(cosineSampleHemisphere(random.next(), random.next()));
                origin = record->hitPoint + normal * PM_EPSILON;
                bounce++;
            }
        }
    }
}