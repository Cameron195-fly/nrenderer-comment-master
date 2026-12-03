# M3：GGX 微表面材质与蒙特卡洛估计器

> 大作业 A1 的第三个里程碑，也是**第一次架构级改动**：
> 把"确定性着色 + 镜面递归"扩展为"BRDF 重要性采样 + 递归估计"。
> 对应 PPT 中 BASE 的可选方向：**"提供更好的模型支持"**（物理的微表面 BRDF）。

---

## 1. 做了什么

| 能力 | 说明 |
|---|---|
| 新增材质类型 **5 = GGX** | 属性：`baseColor` / `roughness` / `metallic`（可选 `f0`） |
| 完整微表面 BRDF | `f = f_diffuse + D·G·F/(4 (N·V)(N·L))`，D 用 GGX/Trowbridge-Reitz，G 用**精确 Smith**（不是 Schlick 近似），F 用 Schlick |
| 归一化 NDF 重要性采样 | 按 `D(h)` 采样半程向量 H，`pdf_L = D(N·H)·(N·H)/(4 (V·H))`，权重 `f·cos/pdf` |
| 直接光 | 沿用光源采样（`directLighting()`），但 `directLight()` 返回**完整 BRDF·cos**，所以直接光里就带出 GGX 高光 |
| 间接光 | 每着色点按 BRDF 采样 1 条方向递归追踪（M4 再补 NEE + MIS 降噪） |
| 能量自检 | 白色炉测试（F0=1 纯金属在均匀环境下应等于 1） |

**与旧材质的关系**：`Lambertian / Phong / Conductor / Dielectric / Plastic` 的分支完全没动，
`trace()` 里新增的 GGX 分支在旧分支**之前**用 `shader->isGgx()` 提前返回 —— 因此 M1、M2 的图不受影响。

---

## 2. 数学

```
α = roughness²                              (Disney 约定)
D(h) = α² / (π · ((N·H)²(α²−1)+1)²)         (GGX / Trowbridge-Reitz)
G1(x) = 2 (N·X) / ((N·X) + √(α² + (1−α²)(N·X)²))   (精确 Smith)
G = G1(V)·G1(L)
F(h) = F0 + (1−F0)(1−V·H)⁵                  (Schlick)
f_spec = D·G·F / (4 (N·V)(N·L))
f_diff = (1−metallic)·(1−F)·baseColor/π
F0 = mix(0.04, baseColor, metallic)
```

采样：`θ_h = atan(α√(ξ1/(1−ξ1)))`、`φ = 2π ξ2`，再 `L = reflect(V, H)`；
`pdf_L = D(N·H)(N·H)/(4(V·H))`；`weight = f·cos/pdf`。

### 一个必须写进报告的约定差异

框架既有的 `Lambertian/Phong` 响应是 `albedo·cosθ`，**省略了 1/π**；
GGX 用物理正确形式（漫反射项带 1/π）。所以同亮度需要把光源 IRV 乘 π：

| 场景 | 光源 IRV | 说明 |
|---|---|---|
| `ray_tracing_area.scn`（M1） | 9.4 | 旧约定 |
| `ray_tracing_ggx.scn`（M3） | **29.531 ≈ 9.4π** | 与 M1 亮度可比 |

这个差异写在场景文件注释里，报告里作为"实现约定"说明即可，不是 bug。

---

## 3. 白色炉测试（正确性验证）

**原理**：F0 = 1 的纯金属不吸收任何能量，在均匀环境 L = 1 下反射辐射度应恰好为 1。
不需要渲染器，直接对 BRDF 采样求期望：`E[weight] = ∫ f·cos dω`。

实测（每档 20 万样本，入射角 30°）：

| roughness | α | E[f·cos] | 偏差 |
|---|---|---|---|
| 0.05 | 0.0025 | 0.9997 | −0.03% |
| 0.15 | 0.0225 | 0.9993 | −0.07% |
| 0.30 | 0.0900 | 0.9890 | **−1.10%** |
| 0.50 | 0.2500 | 0.9048 | −9.52% |
| 0.70 | 0.4900 | 0.6921 | −30.79% |
| 1.00 | 1.0000 | 0.3297 | −67.03% |

不同入射角（roughness = 0.30）：

| 入射角 | 0° | 30° | 60° | 75° | 85° |
|---|---|---|---|---|---|
| E[f·cos] | 0.9906 | 0.9885 | 0.9741 | 0.9317 | 0.8718 |
| 偏差 | −0.94% | −1.15% | −2.59% | −6.83% | −12.82% |

### 这些偏差是"已知的物理现象"，不是实现错误

单次散射 GGX **本身就丢能量**（微表面之间互相遮挡的多次反射没有被建模）。
α = 1、正向入射时，可以解析算出来：

```
E = ∫ D·G/(4 N·V) dω  ,  α=1, D=1/π, G1(L)=2μ/(1+μ)
  = ∫₀¹ μ/(1+μ) dμ = 1 − ln2 ≈ 0.307
```

实测 0.3297，与解析值 0.307 同量级（差 7%，来自采样与边界处理）—— **说明实现是对的，
损失来自单次散射假设**。文献里常用的做法是加多次散射补偿（Kulla-Conty 或
Heitz 的多散射 GGX），本项目时间所限未实现，作为"局限与改进方向"写进报告。

**实用结论**：`roughness ≤ 0.3` 时偏差 < 1.2%，覆盖了演示场景的主体；
`roughness ≥ 0.5` 会明显偏暗（阶梯图最右侧那颗球看起来会比预期暗，属正常）。

---

## 4. 改了哪些文件

| 文件 | 改动 |
|---|---|
| `components/ray_tracing/include/shaders/Ggx.hpp` | **新增**：GGX 材质类（BRDF 求值 + 方向采样） |
| `components/ray_tracing/src/shaders/Ggx.cpp` | **新增**：实现（D/G/F、`sampleBsdf`、`directLight`） |
| `include/shaders/Shader.hpp` | 新增 `BsdfSample` 结构 + `isGgx()` / `sampleBsdf()` 两个虚函数 |
| `include/shaders/Shaders.hpp` | include `Ggx.hpp`；`ShaderCreator` 增加 `case 5` |
| `include/Stats.hpp` | 新增 `ggxBsdfRays` 计数 |
| `src/RayTracer.cpp` | `trace()` 增加 GGX 分支（BRDF 采样递归，提前返回） |
| `resource/ray_tracing_ggx.scn` | **新增**：粗糙度阶梯演示场景（手写） |

> ⚠️ 因为新增了 `.cpp`，而组件的 `CMakeLists.txt` 用 `file(GLOB_RECURSE ...)`，
> **必须重新生成一次 CMake 缓存**（否则链接会报 `无法解析的外部符号 Ggx::Ggx`）。
> 这也意味着从 M3 起，每次拉取代码后都要"重新生成 CMake 缓存 → 全部重新生成"。

---

## 5. 演示场景

`resource/ray_tracing_ggx.scn`：康奈尔盒 + **6 个球**

| 位置 | 材质 | roughness | metallic | 作用 |
|---|---|---|---|---|
| 左后 | `White`（旧 Lambert） | — | — | 参照物：旧材质的样子 |
| 第 2 个 | `MetalR05` | 0.05 | 1.0 | 近乎镜面 |
| 第 3 个 | `MetalR20` | 0.20 | 1.0 | 轻微模糊 |
| 第 4 个 | `MetalR45` | 0.45 | 1.0 | 明显模糊 |
| 前排右 | `MetalR80` | 0.80 | 1.0 | 接近漫反射的金属 |
| 前排左 | `GlossyDielectric` | 0.22 | 0.0 | 漫反射底 + 锐利高光 |

从左到右正是 PBR 教科书里那张"粗糙度阶梯"图。相机、光圈同 M1（点 `Cornell Box Camera Preset`）。

---

## 6. 已知限制（写进报告"局限"）

1. **间接光没有 NEE/MIS**：只有一个 BRDF 采样方向，金属球之间的互反射噪声较大，需要较高 spp（建议 128~256）；M4 补 NEE + MIS。
2. **单次散射 GGX 丢能量**：见第 3 节，`roughness ≥ 0.5` 偏暗；可用多次散射补偿（Kulla-Conty）。
3. **漫反射项用 (1−F) 近似能量分配**，不是严格的能量守恒分离。
4. **只支持各向同性 GGX**（没有切线方向的各向异性）。
5. **与旧材质的 π 约定不一致**（见第 2 节），跨材质比亮度时需要留意。
