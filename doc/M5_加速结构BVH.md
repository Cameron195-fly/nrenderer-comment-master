# M5：BVH(SAH) 加速结构

> 大作业 A1 的第五个里程碑，对应 PPT 的 BASE 条目：
> **"编写加速结构显著改进渲染速度"**。
> 对应提交：`a06d4bc` 之后（M5）。

---

## 1. 做了什么

| 能力 | 说明 |
|---|---|
| **BVH（包围体层次）** | 新增 `accel/Bvh.hpp` + `src/accel/Bvh.cpp`：只切**物体集合**，每个图元恰好属于一个叶节点 |
| **分桶 SAH 划分** | 3 个轴 × 12 个桶，按 `cost = 1 + (A_L·N_L + A_R·N_R)/A_p` 选代价最小的切分 |
| **显式栈 + 近端优先遍历** | 先压远端子节点、后压近端，使近端先被弹出；支持按 `bestT` 提前剪枝 |
| **新渲染器 `RayTracingBVH`** | 与 `RayTracingKDTree` 同一套积分器，只把加速结构换成 BVH |
| **四遍对比 `RayTracingCompare`** | 一次渲染里跑四种方式：直接遍历 / KD-Tree(中位数) / KD-Tree(SAH) / BVH(SAH)，输出耗时、求交次数、加速比与图像一致性 |
| **网格场景** | `resource/ray_tracing_mesh.scn`：恐龙 4000 三角面 + 2 个球 + 康奈尔盒（由 `scripts/gen_m5_mesh_scene.py` 从 `dinosaur.obj` 生成） |
| **统计** | `bvhNodes / bvhLeaves / bvhDepth`，日志按加速结构类型分别打印 |

为什么必须用 4000 个三角面的场景：M1–M4 的盒子里只有 10 个图元，KD-Tree 退化成
**1~3 个节点、最大深度 0~1**（日志里能看到），加速结构根本没有活干。只有图元数量上来，
"求交次数 / 光线"这个指标才有区分度。

---

## 2. 算法要点

### 2.1 BVH 与 KD-Tree 的区别

| | KD-Tree（实验三） | BVH（M5） |
|---|---|---|
| 切什么 | **空间**（轴对齐平面） | **物体集合**（质心划分） |
| 跨平面的图元 | 被"寄放"在内部节点，光线每穿过一层都要测一次 | 不属于任何内节点，**不会被重复测试** |
| 叶子存储 | 叶节点 + 内节点都可能存图元 | 只有叶节点存，图元只出现一次 |
| 包围盒关系 | 子空间不重叠 | 兄弟包围盒可以重叠（SAH 会尽量压小） |
| 构建策略 | 最长轴 + 中位数（可切 SAH） | 每层都做过 SAH 评估 |

### 2.2 分桶 SAH

光线同时命中某个子节点的概率正比于它的表面积，命中后要测 `N` 个图元，于是：

```
cost = C_trav + (A_L / A_p) · N_L + (A_R / A_p) · N_R      （本实现取 C_trav = 1）
```

- 每个轴把质心范围切成 **12 个桶**，线性扫描统计每个桶的包围盒与计数；
- 前缀/后缀扫描得到每个候选切分（共 11 个/轴）的左右面积与计数；
- 取代价最小者；如果它**比不做划分更贵**（`cost ≥ N`），就直接做成叶节点。

复杂度 O(n log n)，比"排序后逐位置试"常数小得多。

### 2.3 遍历

```
显式栈，根节点入栈
while 栈非空:
    node = pop
    if ray_box(node.box, tMin, bestT) 不相交: continue      // 整棵子树剪掉
    if 叶节点: 逐个图元求交，更新 bestT
    else: 按"子包围盒中心在划分轴上的先后 × 射线方向"判断哪个是近端
          先压远端、再压近端  →  近端先被弹出（早期命中、更早剪枝）
```

与递归版相比，显式栈（容量 64）不发生深层递归调用，也不依赖最大深度。

---

## 3. 改了哪些文件

| 文件 | 改动 |
|---|---|
| `include/accel/Primitive.hpp` | **新增**：把 `PrimType` / `Primitive` / `intersectPrimitive` 从 `KdTree.hpp` 抽出来，供 KD-Tree 与 BVH 共用 |
| `include/accel/KdTree.hpp` / `src/accel/KdTree.cpp` | 改 include（不再自带 Primitive 定义），功能不变 |
| `include/accel/Bvh.hpp` / `src/accel/Bvh.cpp` | **新增**：BVH + 分桶 SAH |
| `include/Stats.hpp` | 新增 `bvhNodes / bvhLeaves / bvhDepth` |
| `include/RayTracer.hpp` | 新增 `Bvh bvh;`、`bool useBvh`、`bool kdUseSah`、三参构造、`setKdUseSah()` |
| `src/RayTracer.cpp` | 构建/求交分派（KD / BVH）、日志按加速结构类型分别输出 |
| `src/AdapterBVH.cpp` | **新增**：注册 `RayTracingBVH` |
| `src/AdapterCompare.cpp` | 由"两遍对比"扩展为**四遍**（加 KD-SAH 与 BVH-SAH），新增图像一致性比较 |
| `resource/ray_tracing_mesh.scn` | **新增**：4000 三角面恐龙网格场景（501 KB） |
| `scripts/gen_m5_mesh_scene.py` | **新增**：把 `dinosaur.obj` 展开成 .scn 的生成脚本 |

> ⚠️ 本轮**新增了 `.cpp`**（`Bvh.cpp`、`AdapterBVH.cpp`），而组件用 `file(GLOB_RECURSE ...)` →
> **必须"删除缓存并重新配置" → 全部重新生成**，否则链接会报
> `无法解析的外部符号 Bvh::build` / `RayTracingBVH` 注册不上。

---

## 4. 正确性验证（不依赖渲染器）

脚本：`_verify/bvh_logic_check.py`（仓库外）。用 Python 逐行复刻 `Bvh.cpp` 的构建与遍历逻辑，
在随机图元 + 随机光线上与暴力求交逐条比对：

| 试验 | 图元数 | 节点数 | 叶节点 | 最大深度 | 图元重复/丢失 | 2000 条随机光线与暴力不一致 |
|---|---|---|---|---|---|---|
| 1 | 500 | 345 | 173 | 10 | 0 / 0 | **0** |
| 2 | 5000 | 3343 | 1672 | 14 | 0 / 0 | **0** |
| 3 | 4000（尺度 0.02，近似网格） | 2629 | 1315 | 12 | 0 / 0 | **0** |

即：**每个图元恰好出现在一个叶节点里**（不重不漏），且 BVH 找到的最近交点
与暴力求交**完全一致**（没有漏检）。这是 SAH 划分 + 原地 partition + 近端优先遍历三条逻辑的核心不变量。

> 渲染器层面的最终验证由 `RayTracingCompare` 自动完成：它会把四张图两两比较，
> 输出"最大通道差"，应当为 0.0000（四种加速方式只是求交路径不同，结果必须逐像素一致）。

---

## 5. 演示场景

`resource/ray_tracing_mesh.scn`（由 `scripts/gen_m5_mesh_scene.py` 生成）

| 内容 | 数量 |
|---|---|
| 房间平面 | 5（Lambert，±1.2 宽，天花板 y=2.0） |
| 恐龙网格 | **4000 个三角形**（`dinosaur.obj`，缩放 0.012，落在 y=-1 的地面上） |
| 球 | 2 个（r=0.28，验证加速结构对球与三角形两种图元都成立） |
| 面积光 | 1 盏（0.5×0.5，IRV 9.4） |

构图核算：恐龙包围盒 `x∈[-0.234,0.232] y∈[-1.0,0.390] z∈[2.562,3.738]`，
全部 12000 个顶点投影后**没有出画**（用相机 fov 40°、相机在原点验证过）。

---

## 6. 实测数据（证据，出图后填写）

位置：`doc/evidence/M5/`，二进制为 tag `m5`。

| 图 | 渲染器 | 参数 | 用时 | 求交测试 | 平均每光线 |
|---|---|---|---|---|---|
| `M5_01_bvh_mesh.png` | `RayTracingBVH` | 1920×1080 / 64 spp / depth 6 | 待填 | 待填 | 待填 |
| `M5_02_kdtree_mesh.png` | `RayTracingKDTree` | 同上 | 待填 | 待填 | 待填 |
| `M5_04_compare_log.png` | `RayTracingCompare` 四遍对比 | 320×180 / 8 spp | — | — | — |

> 待补：三种加速方式（KD 中位数 / KD-SAH / BVH-SAH）对直接用时的加速比、
> 求交测试减少倍数、以及"最大通道差"一致性。

---

## 7. 已知限制（写进报告"局限"）

1. **BVH 的包围盒允许重叠**：SAH 只在"切物体集合"的框架内优化，不像 KD-Tree 那样把空间切开；
   三角形很长、彼此交错时重叠会变多（本场景的恐龙网格面片小，重叠不明显）。
2. **只做了静态构建**：没有做动态 BVH / 增量更新；每帧重建。
3. **SAH 用 12 个桶**（分桶近似）：桶越多越接近精确 SAH，构建也越慢。
4. **C_trav = 1、C_isect = 1** 的代价模型是经验值，没有按实测调参。
5. 平面（无限大）不进入加速结构，由 `RayTracer::closestHit` 单独遍历 —— 与实验三一致。
6. **叶子阈值固定 4**，没有按场景自适应。
