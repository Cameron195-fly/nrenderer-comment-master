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
