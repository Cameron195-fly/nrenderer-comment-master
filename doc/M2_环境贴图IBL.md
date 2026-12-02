# M2：环境贴图光照（IBL）

> 大作业 A1 的第二个里程碑。对应 PPT 中 BASE 的可选方向：
> **"提供更好的光源种类、模型支持"**（把环境当作光源）。
> 前置改造见 `doc/场景格式-Begin_Ambient.md`（`.scn` 可自带环境贴图）。

---

## 1. 做了什么

| 能力 | 说明 |
|---|---|
| **背景可见** | 主光线未命中几何体时，按方向采样环境贴图返回颜色（原来是常量黑） |
| **漫反射环境光** | 用预计算的辐照度网格给漫反射表面叠环境光：`L += albedo · (E/π)` |
| **金属/玻璃反射环境** | 复用已有的镜面递归/折射递归 —— 它们的未命中分支同样返回环境贴图，所以金属球会直接反射天空 |
| 无环境贴图时行为不变 | `ambient.type == CONSTANT` 时完全不进 IBL 分支（M1 的场景与结果不受影响） |

## 2. 算法要点

### 2.1 方向 → 球面 UV

```
u = atan2(d.z, d.x) / 2π + 0.5        (横向环绕)
v = acos(clamp(d.y, -1, 1)) / π       (v = 0 是天顶)
```

采样用**双线性插值**，u 环绕、v 夹紧；贴图是 jpg（sRGB），采样后转线性空间再参与光照
（`srgbToLinear`，避免"越算越亮"的经典错误）。

### 2.2 漫反射环境光：预计算辐照度网格

对每个方向 `n`，用余弦加权半球采样估计

```
E(n)/π = (1/N) Σ L(wi)          wi ~ pdf = cosθ/π
```

之所以直接得到 `E/π`：余弦加权采样的估计量恰好是 `(1/N)ΣL`。这样着色时只需

```
L_out = albedo · (E/π)
```

与物理定义 `L_out = (albedo/π)·E` 完全一致。

预计算网格 **16×8 格、每格 512 样本**，启动时一次算完（约 6.5 万次贴图采样，毫秒级），
渲染时按法线方向双线性查表。

### 2.3 白炉自检

均匀白环境（L = 1）下，任何方向都应有 `E/π = 1`。实测（`_verify` 里的单元测试）：

```
[uniform white env]
  sample(+Y)/sample(-Z)                        = 1.0000 / 1.0000   OK
  diffuseLight(+Y/-Y/+X)                       = 1.0000 / 1.0000 / 1.0000  OK
[top-white / bottom-black env]
  diffuseLight(+Y) = 0.9906 ;  diffuseLight(-Y) = 0.0113           OK
[dir -> uv]
  +Y -> v=0.000 ;  -Y -> v=1.000                                   OK
```

上白下黑那条也能说明方向没接反：朝上的法线只"看见"白色半球，最亮约 1；朝下几乎全黑。

## 3. 改了哪些文件

| 文件 | 改动 |
|---|---|
| `components/ray_tracing/include/EnvMap.hpp` | **新增**：球面采样（双线性 + sRGB→线性）+ 辐照度网格预计算与查询 |
| `components/ray_tracing/include/Stats.hpp` | 新增 `envMissRays` / `envDiffuse` 两个计数器 |
| `components/ray_tracing/include/shaders/Shader.hpp` | 新增 `virtual RGB albedo()`（环境光漫反射项需要反照率） |
| `components/ray_tracing/include/shaders/Shaders.hpp` | `Lambertian`/`Phong` 返回 `diffuseColor`；`Conductor`/`Dielectric` 返回 0 |
| `components/ray_tracing/include/RayTracer.hpp` | 新增成员 `EnvMap envMap` |
| `components/ray_tracing/src/RayTracer.cpp` | 渲染开始时构建环境贴图与辐照度网格；未命中分支返回贴图颜色；漫反射加环境光项；日志输出背景命中/环境光着色计数 |
| `scripts/gen_m1_scenes.ps1` | 新增 `ray_tracing_ambient_ibl.scn`（面积光 + 环境贴图）与 `ray_tracing_ibl_only.scn`（纯 IBL） |
| `doc/` | 本文档 |

---

## 4. 场景

| 场景 | 内容 | 用途 |
|---|---|---|
| `ray_tracing_ambient_ibl.scn` | Begin Ambient(env map) + 一个面积光 | **主场景**：直接光 + 环境光混合 |
| `ray_tracing_ibl_only.scn` | 只有 Begin Ambient(env map)，**没有任何光源** | 对照：证明"环境本身就是光源" |

贴图用 `resource/textures/wallhaven-8o77d1.jpg`（0.55 MB，仓库里已有）。
路径在 `.scn` 里写成相对形式 `textures\wallhaven-8o77d1.jpg`，由导入器按 **.scn 所在目录**解析。

## 5. 已知限制（写进报告"局限"）

1. **只做了漫反射环境的低频部分**：辐照度网格 16×8，相当于"预计算的漫反射环境光"，
   比每像素真实积分快得多，但丢失高频细节（例如窗口漏光的方向性）。
2. **Phong/Plastic 的高光不参与 IBL**：环境光只按漫反射项叠加，高光仅来自直接光与镜面反射递归。
3. **没有环境贴图的重要性采样**：主光线命中环境时是直接查表（无噪声），
   但如果后续做路径追踪，环境光源采样需要按亮度分布采样，否则噪声大（M4 处理）。
4. **未做色调映射**：目前仍是 clamp + gamma，HDR 环境贴图会被截断（M6 处理）。
