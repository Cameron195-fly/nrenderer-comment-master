// GGX / Cook-Torrance 微表面材质的实现（大作业 A1 · M3）
#include "shaders/Ggx.hpp"

namespace RayTracing
{
    // ----------------------------- 材质属性读取 -----------------------------
    static float readFloatProp(Material& mtl, const string& key, float defaultValue) {
        using PW = Property::Wrapper;
        auto opt = mtl.getProperty<PW::FloatType>(key);
        if (opt) return (*opt).value;
        return defaultValue;
    }

    static RGB readRGBProp(Material& mtl, const string& key, const RGB& defaultValue) {
        using PW = Property::Wrapper;
        auto opt = mtl.getProperty<PW::RGBType>(key);
        if (opt) return (*opt).value;
        return defaultValue;
    }

    Ggx::Ggx(Material& mtl, vector<Texture>& textures)
        : Shader(mtl, textures)
    {
        baseColor = readRGBProp(mtl, "baseColor", RGB{0.8f, 0.8f, 0.8f});
        roughness = readFloatProp(mtl, "roughness", 0.3f);
        roughness = std::min(std::max(roughness, 0.01f), 1.f);
        metallic  = readFloatProp(mtl, "metallic", 1.f);
        metallic  = std::min(std::max(metallic, 0.f), 1.f);

        // 可选：显式指定 F0（给了就用它，否则由 baseColor/metallic 推导）
        if (mtl.hasProperty("f0")) {
            f0Override = readRGBProp(mtl, "f0", RGB{1.f, 1.f, 1.f});
        }
    }

    RGB Ggx::evalBrdf(const Vec3& V, const Vec3& L, const Vec3& N) const {
        const float NdotL = glm::dot(N, L);
        const float NdotV = glm::dot(N, V);
        if (NdotL <= 0.f || NdotV <= 0.f) return Vec3{0.f};

        const Vec3 H = glm::normalize(V + L);
        const float NdotH = std::max(0.f, glm::dot(N, H));
        const float VdotH = std::max(0.f, glm::dot(V, H));

        // 镜面项：D · G · F / (4 N·V N·L)
        const RGB F = fresnelSchlick(VdotH);
        const float D = distributionGGX(NdotH);
        const float G = geometrySmith(NdotV, NdotL);
        const RGB specular = F * (D * G / (4.f * NdotV * NdotL));

        // 漫反射项：(1-metallic) · baseColor/π · (1-F)  （1-F 近似能量分配）
        const RGB kd = (RGB{1.f} - F) * (1.f - metallic);
        const RGB diffuse = kd * baseColor * (1.f / 3.14159265358979f);

        return diffuse + specular;
    }

    RGB Ggx::directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        // out 是"交点指向光源"的方向，即 L
        const float NdotL = glm::dot(normal, out);
        if (NdotL <= 0.f) return Vec3{0.f};
        return evalBrdf(in, out, normal) * NdotL;
    }

    BsdfSample Ggx::sampleBsdf(const Vec3& in, const Vec3& normal, float u1, float u2) const {
        BsdfSample result;
        result.valid = false;
        result.weight = Vec3{0.f};

        const Vec3 N = glm::normalize(normal);
        const Vec3 V = glm::normalize(in);

        // 以 N 为轴建立切空间
        const Vec3 helper = (fabsf(N.y) < 0.999f) ? Vec3{0.f, 1.f, 0.f} : Vec3{1.f, 0.f, 0.f};
        const Vec3 T = glm::normalize(glm::cross(helper, N));
        const Vec3 B = glm::cross(N, T);

        // ---- 1) 按 NDF 重要性采样半程向量 H ----
        const float a = alpha();
        const float phi = 2.f * 3.14159265358979f * u2;
        const float cosTheta = sqrtf((1.f - u1) / (1.f + (a * a - 1.f) * u1));
        const float sinTheta = sqrtf(std::max(0.f, 1.f - cosTheta * cosTheta));

        const Vec3 Hlocal{sinTheta * cosf(phi), sinTheta * sinf(phi), cosTheta};
        const Vec3 H = glm::normalize(T * Hlocal.x + B * Hlocal.y + N * Hlocal.z);

        // ---- 2) 反射得到出射方向 L ----
        const float VdotH = std::max(1e-4f, glm::dot(V, H));
        const Vec3 L = glm::normalize(2.f * VdotH * H - V);

        const float NdotL = glm::dot(N, L);
        const float NdotV = glm::dot(N, V);
        if (NdotL <= 0.f || NdotV <= 0.f) return result;   // 低于表面，丢弃

        // ---- 3) pdf：由 H 的 NDF 采样转换到 L ----
        const float NdotH = std::max(0.f, glm::dot(N, H));
        const float pdf = distributionGGX(NdotH) * NdotH / (4.f * VdotH);
        if (!(pdf > 1e-8f)) return result;

        // ---- 4) 权重 = f · cos / pdf ----
        const RGB f = evalBrdf(V, L, N);
        result.direction = L;
        result.weight = f * (NdotL / pdf);
        result.pdf = pdf;
        result.valid = true;
        return result;
    }
}
