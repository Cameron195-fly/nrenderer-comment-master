// 具体材质着色器实现（实验三）
#include "shaders/Shaders.hpp"

namespace RayTracing
{
    // 读取材质中的浮点属性
    static float readFloat(Material& mtl, const string& key, float defaultValue) {
        using PW = Property::Wrapper;
        auto opt = mtl.getProperty<PW::FloatType>(key);
        if (opt) return (*opt).value;
        return defaultValue;
    }

    // 读取材质中的颜色属性
    static RGB readRGB(Material& mtl, const string& key, const RGB& defaultValue) {
        using PW = Property::Wrapper;
        auto opt = mtl.getProperty<PW::RGBType>(key);
        if (opt) return (*opt).value;
        return defaultValue;
    }

    // ------------------------------ Lambertian ------------------------------
    Lambertian::Lambertian(Material& mtl, vector<Texture>& textures)
        : Shader(mtl, textures)
    {
        diffuseColor = readRGB(mtl, "diffuseColor", RGB{1.f, 1.f, 1.f});
    }

    RGB Lambertian::directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        // Lambert 漫反射：albedo * max(0, N·L)
        float ndotl = glm::dot(normal, out);
        if (ndotl <= 0.f) return Vec3{0.f, 0.f, 0.f};
        return diffuseColor * ndotl;
    }

    // 大作业 A1 · M4：余弦加权采样漫反射半球方向
    //
    // ⚠️ 这里用**物理**的 Lambert BRDF：f = albedo/π，pdf = cosθ/π，于是
    //        weight = f·cos/pdf = albedo  ≤ 1
    // 一开始我沿用了框架"省略 1/π"的约定（f = albedo，weight = albedo·π ≈ 2.29），
    // 结果每次漫反射弹射都把亮度乘 2.29：7 个顶点就是 87 倍，整张图 99.9% 像素饱和，
    // 而且吞吐量恒大于 1 让俄罗斯轮盘的 q 一直被夹在 0.95（实测终止率只有 5.4%）。
    // DIRECT 模式之所以没暴露这个问题，是因为它的 Lambert 根本不弹射。
    // 补偿方式放在场景侧：PT 用的场景把光源 IRV 乘 π，曝光就与 M1 对齐了。
    BsdfSample Lambertian::sampleDiffuse(const Vec3& in, const Vec3& normal, float u1, float u2) const {
        BsdfSample result;
        const Vec3 N = glm::normalize(normal);
        const Vec3 V = glm::normalize(in);
        if (glm::dot(N, V) <= 0.f) return result;

        Vec3 T{}, B{};
        buildOnb(N, T, B);
        const float r   = sqrtf(std::max(0.f, u1));
        const float z   = sqrtf(std::max(0.f, 1.f - u1));
        const float phi = 2.f * RT_PI * u2;
        const Vec3 L = glm::normalize(T * (r * cosf(phi)) + B * (r * sinf(phi)) + N * z);

        const float NdotL = glm::dot(N, L);
        if (NdotL <= 0.f) return result;

        result.direction = L;
        result.pdf       = NdotL / RT_PI;
        result.weight    = diffuseColor;   // 物理 BRDF：albedo/π 与 pdf=cos/π 相消后就是 albedo
        result.valid     = true;
        return result;
    }

    float Lambertian::pdfBsdf(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        (void)in;
        const float NdotL = glm::dot(glm::normalize(normal), glm::normalize(out));
        return (NdotL > 0.f) ? (NdotL / RT_PI) : 0.f;
    }

    // 物理的 Lambert BRDF·cosθ = (albedo/π)·cosθ
    // 注意：不能直接用 directLight()，那是框架"省略 1/π"的非物理响应，
    // 只有 DIRECT 积分器才该用它（否则 PT 会系统性偏亮 π 倍）。
    RGB Lambertian::neeIntegrand(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        (void)in;
        const float ndotl = glm::dot(normal, out);
        if (ndotl <= 0.f) return Vec3{0.f, 0.f, 0.f};
        return diffuseColor * (ndotl / RT_PI);
    }

    // --------------------------------- Phong --------------------------------
    Phong::Phong(Material& mtl, vector<Texture>& textures)
        : Shader(mtl, textures)
    {
        diffuseColor  = readRGB(mtl, "diffuseColor", RGB{1.f, 1.f, 1.f});
        specularColor = readRGB(mtl, "specularColor", RGB{1.f, 1.f, 1.f});
        specularEx    = readFloat(mtl, "specularEx", 1.f);
        if (specularEx < 1.f) specularEx = 1.f;
    }

    RGB Phong::directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        float ndotl = glm::dot(normal, out);
        if (ndotl <= 0.f) return Vec3{0.f, 0.f, 0.f};
        // 漫反射项
        Vec3 diffuse = diffuseColor * ndotl;
        // 镜面反射项：把光源方向关于法线反射，再与视线方向求夹角
        Vec3 reflectDir = 2.f * ndotl * normal - out;
        float spec = glm::dot(in, reflectDir);
        if (spec < 0.f) return diffuse;
        spec = powf(spec, specularEx);
        return diffuse + specularColor * spec;
    }

    // 大作业 A1 · M4：PT 模式下 Phong 只把漫反射瓣交给 BSDF 采样（高光由 NEE 全权负责）
    BsdfSample Phong::sampleDiffuse(const Vec3& in, const Vec3& normal, float u1, float u2) const {
        BsdfSample result;
        const Vec3 N = glm::normalize(normal);
        const Vec3 V = glm::normalize(in);
        if (glm::dot(N, V) <= 0.f) return result;

        Vec3 T{}, B{};
        buildOnb(N, T, B);
        const float r   = sqrtf(std::max(0.f, u1));
        const float z   = sqrtf(std::max(0.f, 1.f - u1));
        const float phi = 2.f * RT_PI * u2;
        const Vec3 L = glm::normalize(T * (r * cosf(phi)) + B * (r * sinf(phi)) + N * z);

        const float NdotL = glm::dot(N, L);
        if (NdotL <= 0.f) return result;

        result.direction = L;
        result.pdf       = NdotL / RT_PI;
        result.weight    = diffuseColor;   // 物理 BRDF：albedo/π 与 pdf=cos/π 相消后就是 albedo
        result.valid     = true;
        return result;
    }

    float Phong::pdfBsdf(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        (void)in;
        const float NdotL = glm::dot(glm::normalize(normal), glm::normalize(out));
        return (NdotL > 0.f) ? (NdotL / RT_PI) : 0.f;
    }

    // 物理的漫反射项：(albedo/π)·cosθ（与 pdfBsdf = cos/π 配对）
    RGB Phong::neeIntegrand(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        (void)in;
        const float ndotl = glm::dot(normal, out);
        if (ndotl <= 0.f) return Vec3{0.f, 0.f, 0.f};
        return diffuseColor * (ndotl / RT_PI);   // 只有漫反射项，与 pdfBsdf 配对
    }

    // ------------------------------- Conductor ------------------------------
    Conductor::Conductor(Material& mtl, vector<Texture>& textures)
        : Shader(mtl, textures)
    {
        reflectColor = readRGB(mtl, "reflect", RGB{1.f, 1.f, 1.f});
    }

    RGB Conductor::directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        // 理想镜面没有漫反射项，颜色全部来自反射光线
        return Vec3{0.f, 0.f, 0.f};
    }

    // ------------------------------- Dielectric -----------------------------
    Dielectric::Dielectric(Material& mtl, vector<Texture>& textures)
        : Shader(mtl, textures)
    {
        iorValue = readFloat(mtl, "ior", 1.5f);
        if (iorValue < 1.0001f) iorValue = 1.5f;
        absorbed = readRGB(mtl, "absorbed", RGB{1.f, 1.f, 1.f});
    }

    RGB Dielectric::directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const {
        // 玻璃的直接光照由反射/折射递归结果决定，这里不再叠加漫反射
        return Vec3{0.f, 0.f, 0.f};
    }
}
