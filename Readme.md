服务于本科教学的三维渲染系统
---

# 环境配置

+ 操作系统: `Windows 10`
+ 编译器: `MSVC(Visual Studio 2019)`
+ `Opengl 3.3` 以上
+ `CMake 3.18`以上

# 编译说明

1. 打开`./code`所在文件夹->右键->使用`Visual Studio`打开
2. 项目->生成CMake缓存

    ![](./doc/image/rdm_1.png)
3. 生成->全部重新生成

    ![](./doc/image/rdm_2.png)
4. 选择启动项

    ![](./doc/image/rdm_3.png)

*注: 不喜欢用CMake的同学可以通过CMake生成vs工程使用*

> **配置建议**: CMake 缓存默认生成的是 `x64-Debug`(`/Od /Ob0 /RTC1`), 调试方便但渲染极慢
> (光子映射在 Debug 下要跑十几分钟, Release 只要十几秒)。做渲染实验请切换到 **`x64-Release`**。
> 另外 `code/CMakeLists.txt` 里已加 `/utf-8`, 保证界面中文不显示成问号。

# 如何写我自己的渲染算法(重要)
本项目使用了一个简单的插件注册系统
1. 打开`./code/components`文件夹
2. 复制`RenderExample`文件夹, 并将其修改成你自己喜欢的名字
3. 修改复制后的文件夹里的`CMakeLists.txt`文件
    ```CMake
    ...
    # 将"RenderExample"修改为你自己喜欢的名字, 千万不要和别的文件夹里的名字重复
    set(MY_COMPONENT_NAME "RenderExample")
    ...
    ```
4. 修改`./code/components/CMakeLists.txt`
    ```CMake

    ...
    # 添加
    add_subdirectory("./我的文件夹")
    ```
5. 继承类`NRenderer::RenderComponent`, 并且重写`void render(...)`函数
    ```C++
    // 详情请看RenderExample示例
    class Adapter : public NRenderer::RenderComponent {
        virtual void render(NRenderer::SharedScene spScene) {
            ....
        }   
    };
    ```
6. 注册插件
    ```C++
    + 参数1 -> 插件名称，不要写中文
    + 参数2 -> 插件的描述
    + 参数3 -> 注册的类, 类的名字
    REGISTER_RENDERER(Render, RenderTest, A);
    ```
7. 重新生成CMake缓存并且重新编译插件

# 使用方法

##  导入场景文件

![](./doc/image/rdm_4.png)

##  修改材质信息

![](./doc/image/rdm_5.png)

## 修改场景参数

![](doc/image/rdm_6.png)

## 选择渲染方法并渲染

![](./doc/image/rdm_7.png)

## 切换渲染结果/快速预览

![](./doc/image/rdm_8.png)

# 样例算法(持续添加...)

## Ray Cast
向场景中投射光线, 计算直接光照. 计算方法为(Phong, 忽略了环境光)
$$
L_o = k_d\cdot Li + k_s\cdot Li(V \cdot R)^p
$$

场景文件为 `ray_cast_cornel.scn`

渲染结果:
![](doc/image/rdm_9.png)

## Simple Path Tracer
使用Monte Carlo方法计算光照, 不支持网格, 仅支持漫反射材质

场景文件`path_tracing_cornel.scn`

渲染结果(采样数2048)
![](./doc/image/rdm_10.png)

## Ray Tracing + KD-Tree (实验三)
基础光线追踪 + KD-Tree 加速结构, 新增组件 `code/components/ray_tracing`, 加载后提供三个渲染器:

| 渲染器 | 说明 |
| --- | --- |
| `RayTracing` | 基础光线追踪, 遍历场景中所有几何体求交(对照组) |
| `RayTracingKDTree` | 同样的追踪与着色, 用 KD-Tree 加速求交 |
| `RayTracingCompare` | 一次渲染先后跑两遍, 在日志面板输出加速前后性能对比报告 |

支持: Lambert 漫反射 / Phong 高光 / 导体镜面反射 / 玻璃折射(斯涅尔定律 + 菲涅尔) / 点光源阴影 / 递归追踪 /
每像素多重采样抗锯齿 / 多线程渲染; 几何体支持球体、三角形、平面, 以及由 `.obj` 导入的网格(自动展开成三角形)。

场景文件: `ray_tracing_cornell.scn`(镜面球 + 玻璃球 + 金字塔)、`ray_tracing_stress.scn`(2520 个三角形, 用于性能对比)

使用说明见 [doc/exp3/实验三操作与截图指南.md](./doc/exp3/实验三操作与截图指南.md),
实验总结见 `doc/exp3/实验三实验总结.docx`。

## Photon Mapping (实验四)
在漫反射康奈尔盒场景上实现两遍法光子映射, 新增组件 `code/components/photon_mapping`, 加载后提供三个渲染器:

| 渲染器 | 说明 |
| --- | --- |
| `PhotonMapping` | 完整的光子映射渲染: 先建全局光子图, 再从相机出发渲染(直接光照用面光源采样, 间接光照查光子图做密度估计) |
| `PhotonMapViewer` | 光子图可视化: 把每个光子投影到像素平面, 颜色表示光子通量 |
| `PhotonEnergyAudit` | 能量守恒统计: 自动用 10000/20000/30000/50000/60000/80000/100000 个光子各建一次图, 在日志里输出能量账本与统计表, 并输出 2x2 的光子图对比图 |

+ 光子图存储在**平衡 KD 树**中(最长轴 + 中位数划分), 支持 K 近邻查询, 用于"球体膨胀到恰好包含 K 个光子"的密度估计;
+ 光子弹射使用**俄罗斯轮盘赌**, 存活概率 `q = max(albedo)`, 存活光子按 `1/q` 补偿以保证无偏;
+ 同时维护**能量账本**: 轮盘赌吸收 / 逃逸出盒口 / 弹射次数截断 三项之和恒等于发射总能量, 且光子图存储的总通量与光子数量无关;
+ 新增渲染参数: `Render Settings` 面板里的 `Photon Nums`(光子数量 10000~100000) 与 `Photon K`(密度估计的近邻光子数);
+ 新增一个相机预设按钮 `Cornell Box Camera Preset`, 一键把相机设置成康奈尔盒的视角。

实验总结见 `doc/exp4/实验四实验总结.docx`(同名 `.pdf` 为提交版)。

## Path Tracing 导体材质(代码未提供，需要自己实现)
导体材质，即金属，具有镜面反射效果。

$$
    f_{BRDF}(x, w_i, w_o) = F_r(w_r)\frac{\delta(w_i-w_r)}{cos \theta_i} \\
$$
$\delta(x)满足:$
$$
    \delta(x) = 
    \begin{equation}
    \left\{
                \begin{array}{lr}
                \infin & x = 0 \\
                0 & x \neq0 \\
                \end{array}
    \right.
    \end{equation} \\
    \begin{equation}
    \int \delta(x)dx = 1
    \end{equation}
$$
其中,
  - $w_r$为反射光线
  - $F_r(w_r)$为菲涅尔项

![](./doc/image/rdm_11.png)

## Path Tracing 绝缘体材质(代码未提供，需要自己实现)
绝缘体，例如玻璃


![](./doc/image/rdm_12.png)


## Path Tracing 实现Enviroment Map 光源

![](./doc/image/rdm_13.png)

# 其他

[代码说明(intro.md)](./doc/intro.md)
