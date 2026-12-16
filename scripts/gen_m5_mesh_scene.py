# -*- coding: utf-8 -*-
"""生成 M5 的三角网格演示场景（大作业 A1 · M5）

把 resource/dinosaur.obj（4000 个三角面）展开成 .scn 的 Triangle 图元，
外面套一个康奈尔盒 + 一盏面积光，得到 resource/ray_tracing_mesh.scn。

为什么要展开成 .scn 而不是直接引用 obj：
  框架的 .scn 导入器没有"引用外部模型"的语法，模型只能从 UI 导入；
  把三角形写进 .scn 才能保证证据可复现（一个文件说清楚场景里有什么）。

用法：python scripts/gen_m5_mesh_scene.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OBJ = os.path.join(ROOT, "resource", "dinosaur.obj")
OUT = os.path.join(ROOT, "resource", "ray_tracing_mesh.scn")

# ---- 恐龙网格的摆放 ----
SCALE = 0.012                 # obj 高约 115.8 单位 -> 缩放到 1.39 世界单位
SHIFT_Y = -1.0 - (-57.9099 * SCALE)   # 让模型最低点落在 y = -1（地面）上
SHIFT_Z = 3.15                # 放在盒子中间偏后


def load_obj(path):
    verts = []
    faces = []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                verts.append((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("f "):
                idx = [int(t.split("/")[0]) for t in line.split()[1:]]
                # 只处理三角面（这个 obj 全是三角形）
                if len(idx) == 3:
                    faces.append(idx)
    return verts, faces


def transform(v):
    return (v[0] * SCALE, v[1] * SCALE + SHIFT_Y, v[2] * SCALE + SHIFT_Z)


def normal_of(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    n = (nx * nx + ny * ny + nz * nz) ** 0.5
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    return (nx / n, ny / n, nz / n)


def main():
    verts, faces = load_obj(OBJ)
    print("obj: %d 顶点, %d 三角面" % (len(verts), len(faces)))

    lines = []
    lines.append("# 三角网格演示场景（大作业 A1 · M5：BVH(SAH) 加速结构）")
    lines.append("# 由 scripts/gen_m5_mesh_scene.py 从 resource/dinosaur.obj 生成，请勿手工修改。")
    lines.append("#")
    lines.append("# 用途：同一场景分别用 RayTracing（暴力）/ RayTracingKDTree / RayTracingBVH")
    lines.append("#       渲染，比较三种求交方式的用时、求交次数与加速比。")
    lines.append("# 4000 个三角面才让加速结构的差别真正显现出来 —— M1~M4 的盒子只有 10 个图元，")
    lines.append("# KD-Tree 退化成 1~3 个节点，加速结构基本没活干。")
    lines.append("#")
    lines.append("# 相机：点 UI 的 \"Cornell Box Camera Preset\"（position 0,0,0 / lookAt 0,0,1028 / fov 40）")
    lines.append("# Aspect 用 1.777778（1920x1080）；建议 Integrator = Direct（M1–M3 的行为）。")
    lines.append("#")
    lines.append("# 网格缩放 %.3f、y 平移 %.4f、z 平移 %.2f：模型高约 115.8 个 obj 单位，" % (SCALE, SHIFT_Y, SHIFT_Z))
    lines.append("# 缩放到 1.39 世界单位并让最低点落在 y=-1 的地面上，z 居中在 %.2f。" % SHIFT_Z)
    lines.append("")
    lines.append("Begin Material")
    lines.append("")
    lines.append("Material White")
    lines.append("Prop diffuseColor RGB 0.73 0.73 0.73")
    lines.append("")
    lines.append("Material Red")
    lines.append("Prop diffuseColor RGB 0.63 0.065 0.05")
    lines.append("")
    lines.append("Material Green")
    lines.append("Prop diffuseColor RGB 0.14 0.45 0.091")
    lines.append("")
    lines.append("# 恐龙用自己的颜色，与白墙区分开")
    lines.append("Material Dino")
    lines.append("Prop diffuseColor RGB 0.52 0.56 0.66")
    lines.append("")
    lines.append("End")
    lines.append("")

    # ---- 房间：五个平面 ----
    lines += [
        "# ---- 房间：五个平面（朝内法线），前面 z=1 开口给相机，左右 ±1.2、天花板 y=2.0 ----",
        "Begin Model",
        "Model Room",
        "",
        "Plane LeftWall Red",
        "N 1 0 0",
        "P -1.2 -1 1",
        "U 0 3 0",
        "V 0 0 3",
        "",
        "Plane RightWall Green",
        "N -1 0 0",
        "P 1.2 -1 1",
        "U 0 3 0",
        "V 0 0 3",
        "",
        "Plane Floor White",
        "N 0 1 0",
        "P -1.2 -1 1",
        "U 2.4 0 0",
        "V 0 0 3",
        "",
        "Plane Ceiling White",
        "N 0 -1 0",
        "P -1.2 2 1",
        "U 2.4 0 0",
        "V 0 0 3",
        "",
        "Plane BackWall White",
        "N 0 0 -1",
        "P -1.2 -1 4",
        "U 2.4 0 0",
        "V 0 3 0",
        "",
        "End",
        "",
        "# ---- 两个球（让场景里同时有球和三角形，验证加速结构对两种图元都成立）----",
        "Begin Model",
        "Model Spheres",
        "",
        "Sphere LeftBall White",
        "N 0 0 1",
        "P -0.85 -0.72 3.05",
        "R 0.28",
        "",
        "Sphere RightBall Dino",
        "N 0 0 1",
        "P 0.85 -0.72 3.05",
        "R 0.28",
        "",
        "End",
        "",
        "# ---- 恐龙：%d 个三角面 ----" % len(faces),
        "Begin Model",
        "Model Dinosaur",
        "",
    ]

    tv = [transform(v) for v in verts]
    for i, (a, b, c) in enumerate(faces):
        pa, pb, pc = tv[a - 1], tv[b - 1], tv[c - 1]
        nx, ny, nz = normal_of(pa, pb, pc)
        lines.append("Triangle DinoTri%d Dino" % i)
        lines.append("N %.4f %.4f %.4f" % (nx, ny, nz))
        lines.append("V1 %.4f %.4f %.4f" % pa)
        lines.append("V2 %.4f %.4f %.4f" % pb)
        lines.append("V3 %.4f %.4f %.4f" % pc)
        lines.append("")

    lines += [
        "End",
        "",
        "# 面积光：0.5x0.5，IRV 9.4（DIRECT 那套 Lambert 标定，本场景用 Integrator = Direct）",
        "Begin Light",
        "Area TopLight",
        "IRV 9.4 9.4 9.4",
        "P -0.25 1.62 2.30",
        "U 0.5 0 0",
        "V 0 0 0.5",
        "End",
        "",
    ]

    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))
    print("写出 %s (%d 行, %.1f KB)" % (OUT, len(lines), os.path.getsize(OUT) / 1024.0))


if __name__ == "__main__":
    main()
