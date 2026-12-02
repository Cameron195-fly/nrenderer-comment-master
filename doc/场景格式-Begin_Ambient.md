# 场景格式扩展：`Begin Ambient`

> 大作业 A1 · M2 的前置改造。目的：让 `.scn` **自带环境光 / 环境贴图**，出图只需"导入场景 → Render"两步，可完全复现。

---

## 1. 语法

```
Begin Ambient
Type EnvironmentMap                      # Constant | EnvironmentMap
Ambient 0.0 0.0 0.0                      # Type=Constant 时使用的环境光颜色
MapTexture textures\wallhaven-8o77d1.jpg # 相对本 .scn 所在目录；也可写绝对路径
End
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `Type` | 否 | `Constant`（默认）或 `EnvironmentMap`。大小写不敏感，也接受 `EnviromentMap` 这种拼写 |
| `Ambient` | 否 | 三个浮点数，`Constant` 模式下的环境光颜色 |
| `MapTexture` | 否 | 环境贴图路径。**相对路径以 .scn 文件所在目录为基准**解析 |
| `End` | 是 | 块结束 |

### 几个行为细节

- **只写 `MapTexture` 不写 `Type`** → 自动按 `EnvironmentMap` 处理（避免"写了贴图却不生效"的静默失败）；
- **贴图找不到** → 导入失败并报错，**不会**留下半成品场景（见下节回滚）；
- **同路径贴图去重**：同一张图被多个场景引用时只加载一次，不重复占显存；
- **贴图对象进 `Asset::textureItems`**，`Scene` 里的 `ambient.environmentMap` 就是它的 Handle。

---

## 2. 与旧行为的关系（关键）

```
场景里有 Begin Ambient  → 用场景声明的环境光
场景里没有 Begin Ambient → 不动当前环境光，沿用 UI 面板的 AmbientSettings
```

这条语义保证了：

- 现有 8 个 M1 场景（以及实验三/四的 `pt_glass.scn` 等）**行为完全不变**；
- 想手动调环境光时仍然可以用 `Scene` 面板，不会被场景文件强制覆盖。

导入成功后，若有 `Begin Ambient`，`AssetView` 会把解析结果**同步回 `Scene` 面板**
（`ambientSettings.type / ambient / mapTexture`），所以面板显示与实际渲染一致。

---

## 3. 实现要点（改了哪些文件）

| 文件 | 改动 |
|---|---|
| `app/include/asset/Asset.hpp` | 新增 `bool hasAmbient` 与 `Ambient ambient`；`#include "scene/Scene.hpp"` |
| `app/include/importer/ScnImporter.hpp` | 声明 `parseAmbient(asset, file, sceneDir)` |
| `app/src/importer/ScnImporter.cpp` | 实现 `parseAmbient`；`import()` 里计算 `sceneDir`、保存旧 ambient 快照、失败时回滚；`Begin` 分派新增 `Ambient` 分支 |
| `app/src/asset/SceneBuilder.cpp` | `buildAmbient()` 优先用 `asset.hasAmbient ? asset.ambient : ambientSettings` |
| `app/src/ui/views/AssetView.cpp` | 导入成功后把场景 ambient 同步到 UI 面板 |

贴图加载直接复用 `TextureImporter`（`asset.textureItems` + OpenGL 纹理），没有引入任何库。

---

## 4. 复现与验证

### 4.1 解析验证

```
导入 resource/ray_tracing_ambient_ibl.scn
```

- `Log` 面板应显示 `成功导入: ...ray_tracing_ambient_ibl.scn`；
- `Asset → Textures` 标签里应多出 `textures\wallhaven-8o77d1.jpg`；
- `Scene` 面板的 `Ambient` 区域应自动变成 `Environment Map` 并选中该贴图。

> 当前渲染器（M1 版本）还没实现 IBL，所以这张图渲染出来环境光仍是黑的 —— **这是预期的**，
> M2 实现环境贴图光照后才会真正亮起来。

### 4.2 零影响验证（重要）

8 个 M1 场景都没有 `Begin Ambient`，因此走的是原来的 `AmbientSettings` 分支。验证方法：

1. 用当前版本重新渲染一次 `ray_tracing_area.scn`（参数同套 A：1920×1080 / 64 spp / depth 6 / Aspect 1.777778）；
2. 与已有的 `M1_01_area_softshadow.png` 比较 SHA256；
3. **哈希相同 = 框架扩展没有改变既有渲染结果**（渲染器种子固定、线程划分固定，输出是确定的）。

这条结论可以直接写进报告："框架格式扩展未改变既有场景的渲染结果（逐字节一致）"。
