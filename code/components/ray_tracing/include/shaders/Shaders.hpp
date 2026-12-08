#pragma once
#ifndef __RT_SHADERS_HPP__
#define __RT_SHADERS_HPP__

// 具体材质着色器（实验三）
//   材质类型 0 -> Lambertian 纯漫反射
//   材质类型 1 -> Phong      漫反射 + 高光
//   材质类型 2 -> Dielectric 玻璃（折射 + 反射，斯涅尔定律）
//   材质类型 3 -> Conductor  镜面/金属（纯反射）
//   材质类型 4 -> Plastic    漫反射 + 高光（塑料）
// 材质类型与 scene/Material.hpp、app/templates/MaterialTemplates.hpp 保持一致。

#include <vector>

#include "Shader.hpp"
#include "Ggx.hpp"        // GGX 微表面材质（大作业 A1 · M3）
#include "geometry/vec.hpp"

namespace RayTracing
{
    // 漫反射材质
    class Lambertian : public Shader
    {
    protected:
        RGB diffuseColor = {1.f, 1.f, 1.f};

    public:
        Lambertian(Material& mtl, vector<Texture>& textures);
        RGB directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
        RGB albedo() const override { return diffuseColor; }   // 环境光漫反射项用
        // 大作业 A1 · M4：路径追踪的漫反射弹射（余弦采样，权重 = albedo·π，沿用框架约定）
        BsdfSample sampleDiffuse(const Vec3& in, const Vec3& normal, float u1, float u2) const override;
        float pdfBsdf(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
        // PT 模式用物理的 (albedo/π)·cosθ，而不是 directLight() 的非物理 albedo·cosθ
        RGB neeIntegrand(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
    };

    // Phong 材质
    class Phong : public Shader
    {
    protected:
        RGB diffuseColor  = {1.f, 1.f, 1.f};
        RGB specularColor = {1.f, 1.f, 1.f};
        float specularEx  = 1.f;

    public:
        Phong(Material& mtl, vector<Texture>& textures);
        RGB directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
        RGB albedo() const override { return diffuseColor; }   // 环境光漫反射项用
        // 大作业 A1 · M4：PT 模式下只把漫反射瓣交给 BSDF 采样，
        // 高光项则由 NEE 全权负责（所以 neeIntegrand 要覆盖成纯漫反射，避免 MIS 权重不配对）。
        BsdfSample sampleDiffuse(const Vec3& in, const Vec3& normal, float u1, float u2) const override;
        float pdfBsdf(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
        RGB neeIntegrand(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
    };

    // 导体（金属/镜子）：只做镜面反射
    class Conductor : public Shader
    {
    protected:
        RGB reflectColor = {1.f, 1.f, 1.f};

    public:
        Conductor(Material& mtl, vector<Texture>& textures);
        RGB directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
        bool isMirror() const override { return true; }
        // 理想镜面没有漫反射项（M1：跳过直接光照采样）
        bool isPureSpecular() const override { return true; }
        RGB albedo() const override { return Vec3{0.f}; }   // 镜面没有漫反射环境光
        RGB mirrorColor() const override { return reflectColor; }
    };

    // 透明介质（玻璃）：折射 + 反射
    class Dielectric : public Shader
    {
    protected:
        float iorValue = 1.5f;
        RGB absorbed = {1.f, 1.f, 1.f};

    public:
        Dielectric(Material& mtl, vector<Texture>& textures);
        RGB directLight(const Vec3& in, const Vec3& out, const Vec3& normal) const override;
        bool isDielectric() const override { return true; }
        // 纯透射介质同样没有漫反射项（M1：跳过直接光照采样）
        bool isPureSpecular() const override { return true; }
        RGB albedo() const override { return Vec3{0.f}; }   // 纯透射没有漫反射环境光
        float ior() const override { return iorValue; }
        RGB transmittance() const override { return absorbed; }
    };

    // 塑料：漫反射 + 高光
    class Plastic : public Phong
    {
    public:
        Plastic(Material& mtl, vector<Texture>& textures)
            : Phong(mtl, textures)
        {}
    };

    // 着色器工厂：根据材质类型创建对应的着色器
    class ShaderCreator
    {
    public:
        ShaderCreator() = default;

        SharedShader create(Material& mtl, vector<Texture>& textures) {
            switch (mtl.type)
            {
            case 0:  return make_shared<Lambertian>(mtl, textures);
            case 1:  return make_shared<Phong>(mtl, textures);
            case 2:  return make_shared<Dielectric>(mtl, textures);
            case 3:  return make_shared<Conductor>(mtl, textures);
            case 4:  return make_shared<Plastic>(mtl, textures);
            case 5:  return make_shared<Ggx>(mtl, textures);        // 大作业 A1 · M3
            default: return make_shared<Lambertian>(mtl, textures);
            }
        }
    };
}

#endif
