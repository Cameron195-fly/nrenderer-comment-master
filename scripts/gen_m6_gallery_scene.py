# -*- coding: utf-8 -*-
"""生成 M6 的“多几何体画廊”场景（大作业 A1 · M6）

在康奈尔盒里放三种**非球**几何 + 一个球，四种材质：
  - 恐龙（dinosaur.obj，4000 三角面）  Lambert（蓝灰）
  - 立方体（cube.obj，12 面，边长 0.5） Lambert（金色）
  - 三棱柱（程序生成，8 个三角面）      Conductor（镜面）
  - 球（r=0.20）                        GGX 金属（roughness 0.25）
这样 M6 的画廊里“几何体种类”和“材质种类”都是全的。

房间与光源完全沿用 ray_tracing_pt_cornell.scn（±1.2 宽 / 天花板 2.0 / IRV 9.4π），
所以本场景也是给 **PathTracing** 用的（物理 BRDF + 物理单位的光源）。

用法：python scripts/gen_m6_gallery_scene.py
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
DINO = os.path.join(ROOT, "resource", "dinosaur.obj")
CUBE = os.path.join(ROOT, "resource", "cube.obj")
OUT = os.path.join(ROOT, "resource", "ray_tracing_gallery.scn")

# 恐龙摆放（与 gen_m5_mesh_scene.py 同一套缩放，只是换了位置）
DINO_SCALE = 0.012
DINO_SHIFT_Y = -1.0 - (-57.9099 * DINO_SCALE)   # 最低点落在 y=-1
DINO_X = -0.78
DINO_Z = 3.28

# 立方体：边长 0.5，底面贴地
CUBE_SIZE = 0.5
CUBE_X = 0.70
CUBE_Z = 3.15

# 三棱柱：正三角形底（外接圆半径 R），高 H，底面贴地
PRISM_R = 0.25
PRISM_H = 0.65
PRISM_X = 0.18
PRISM_Z = 3.10


def load_obj(path, scale=1.0, shift=(0.0, 0.0, 0.0)):
    verts, faces = [], []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                verts.append((float(p[1]) * scale + shift[0],
                              float(p[2]) * scale + shift[1],
                              float(p[3]) * scale + shift[2]))
            elif line.startswith("f "):
                idx = [int(t.split("/")[0]) for t in line.split()[1:]]
                if len(idx) == 3:
                    faces.append(idx)
    return verts, faces


def normal_of(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    n = (nx * nx + ny * ny + nz * nz) ** 0.5
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    return (nx / n, ny / n, nz / n)


def face_outward(a, b, c, center):
    """若面法线与'面心->体心'同向则翻面（保证法线朝外）"""
    n = normal_of(a, b, c)
    fx = (a[0] + b[0] + c[0]) / 3.0 - center[0]
    fy = (a[1] + b[1] + c[1]) / 3.0 - center[1]
    fz = (a[2] + b[2] + c[2]) / 3.0 - center[2]
    if n[0] * fx + n[1] * fy + n[2] * fz < 0.0:
        b, c = c, b
        n = normal_of(a, b, c)
    return (a, b, c), n


def emit_tri(lines, name, mat, a, b, c, n):
    lines.append("Triangle %s %s" % (name, mat))
    lines.append("N %.4f %.4f %.4f" % n)
    lines.append("V1 %.4f %.4f %.4f" % a)
    lines.append("V2 %.4f %.4f %.4f" % b)
    lines.append("V3 %.4f %.4f %.4f" % c)
    lines.append("")


def main():
    lines = []
    lines.append("# 多几何体画廊场景（大作业 A1 · M6）")
    lines.append("# 由 scripts/gen_m6_gallery_scene.py 生成，请勿手工修改。")
    lines.append("#")
    lines.append("# 内容：康奈尔盒 + 恐龙（4000 三角面，Lambert）+ 立方体（12 面，Lambert）")
    lines.append("#       + 三棱柱（8 面，Conductor 镜面）+ 球（GGX 金属 roughness 0.25）")
    lines.append("# 用途：一张图同时展示多种几何与多种材质；给画廊用，")
    lines.append("#       配合 Tone Mapping = ACES / Exposure = 1.00 渲染。")
    lines.append("#")
    lines.append("# 相机：点 UI 的 \"Cornell Box Camera Preset\"；Aspect 1.777778（1920x1080）")
    lines.append("# Integrator 建议 PathTracing（NEE+MIS+RR 全开），Render Component 用 RayTracingBVH")
    lines.append("# （恐龙 4000 面 + 立方体 + 棱柱 = 4020 个三角形，BVH 能明显加速）。")
    lines.append("#")
    lines.append("# 光源与 ray_tracing_pt_cornell.scn 完全一致：IRV = 9.4π ≈ 29.531（物理单位）。")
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
    lines.append("# 恐龙：蓝灰")
    lines.append("Material Dino")
    lines.append("Prop diffuseColor RGB 0.52 0.56 0.66")
    lines.append("")
    lines.append("# 立方体：金色（Lambert）")
    lines.append("Material Gold")
    lines.append("Prop diffuseColor RGB 0.80 0.60 0.20")
    lines.append("")
    lines.append("# 三棱柱：理想镜面（类型 3）")
    lines.append("Material Mirror 3")
    lines.append("Prop reflect RGB 0.95 0.95 0.95")
    lines.append("")
    lines.append("# 球：GGX 金属（类型 5，roughness 0.25）")
    lines.append("Material GlossyMetal 5")
    lines.append("Prop baseColor RGB 0.95 0.90 0.85")
    lines.append("Prop roughness Float 0.25")
    lines.append("Prop metallic Float 1.0")
    lines.append("")
    lines.append("End")
    lines.append("")

    # ---- 房间（与 pt_cornell 一致）----
    lines += [
        "# ---- 房间：±1.2 宽，地板 y=-1，天花板 y=2.0，后墙 z=4 ----",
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
    ]

    # ---- 球（GGX 金属）----
    lines += [
        "# ---- 球：GGX 金属，r=0.20，放在中间偏左 ----",
        "Begin Model",
        "Model SphereModel",
        "",
        "Sphere MetalBall GlossyMetal",
        "N 0 0 1",
        "P -0.28 -0.80 2.98",
        "R 0.20",
        "",
        "End",
        "",
    ]

    # ---- 恐龙 ----
    dv, df = load_obj(DINO, DINO_SCALE,
                      (DINO_X, DINO_SHIFT_Y, DINO_Z))
    lines += ["# ---- 恐龙：%d 个三角面（dinosaur.obj）----" % len(df),
              "Begin Model", "Model Dinosaur", ""]
    for i, (a, b, c) in enumerate(df):
        pa, pb, pc = dv[a - 1], dv[b - 1], dv[c - 1]
        n = normal_of(pa, pb, pc)
        emit_tri(lines, "DinoTri%d" % i, "Dino", pa, pb, pc, n)
    lines += ["End", ""]

    # ---- 立方体（cube.obj）----
    cv, cf = load_obj(CUBE, CUBE_SIZE,
                      (CUBE_X - CUBE_SIZE * 0.5, -1.0, CUBE_Z - CUBE_SIZE * 0.5))
    cc = (CUBE_X, -1.0 + CUBE_SIZE * 0.5, CUBE_Z)
    lines += ["# ---- 立方体：cube.obj，边长 %.2f ----" % CUBE_SIZE,
              "Begin Model", "Model Cube", ""]
    for i, (a, b, c) in enumerate(cf):
        pa, pb, pc = cv[a - 1], cv[b - 1], cv[c - 1]
        (pa, pb, pc), n = face_outward(pa, pb, pc, cc)
        emit_tri(lines, "CubeTri%d" % i, "Gold", pa, pb, pc, n)
    lines += ["End", ""]

    # ---- 三棱柱（程序生成）----
    def base_pt(angle_deg, y):
        ang = math.radians(angle_deg)
        return (PRISM_X + PRISM_R * math.cos(ang), y,
                PRISM_Z + PRISM_R * math.sin(ang))

    y0, y1 = -1.0, -1.0 + PRISM_H
    # 朝向：让一条竖直棱正对相机（底面顶点角 150/270/30）。原来的 90/210/330
    # 会让一个平面正对相机，镜面直接反射"没有前墙的盒口"（环境 0 → 纯黑矩形）；
    # 旋转 60° 后两个可见面法线偏 ±30°，分别反射左右两面彩墙（红 / 绿）。
    A0, B0, C0 = base_pt(150, y0), base_pt(270, y0), base_pt(30, y0)
    A1, B1, C1 = base_pt(150, y1), base_pt(270, y1), base_pt(30, y1)
    pc0 = (PRISM_X, -1.0 + PRISM_H * 0.5, PRISM_Z)
    prism_tris = [
        (A0, B0, C0), (A1, B1, C1),      # 下底 / 上底
        (A0, B0, B1), (A0, B1, A1),      # 侧面 1
        (B0, C0, C1), (B0, C1, B1),      # 侧面 2
        (C0, A0, A1), (C0, A1, C1),      # 侧面 3
    ]
    lines += ["# ---- 三棱柱：正三角形底（外接圆半径 %.2f）、高 %.2f，Conductor 镜面 ----"
              % (PRISM_R, PRISM_H),
              "Begin Model", "Model Prism", ""]
    for i, (a, b, c) in enumerate(prism_tris):
        (a, b, c), n = face_outward(a, b, c, pc0)
        emit_tri(lines, "PrismTri%d" % i, "Mirror", a, b, c, n)
    lines += ["End", ""]

    # ---- 面积光（与 pt_cornell 一致）----
    lines += [
        "# 面积光：0.5x0.5，IRV = 9.4π ≈ 29.531（物理单位，见 ray_tracing_pt_cornell.scn 的说明）",
        "Begin Light",
        "Area TopLight",
        "IRV 29.531 29.531 29.531",
        "P -0.25 1.62 2.30",
        "U 0.5 0 0",
        "V 0 0 0.5",
        "End",
        "",
    ]

    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))
    print("恐龙 %d 面 + 立方体 %d 面 + 三棱柱 %d 面 = %d 三角面"
          % (len(df), len(cf), len(prism_tris), len(df) + len(cf) + len(prism_tris)))
    print("写出 %s (%d 行, %.1f KB)" % (OUT, len(lines), os.path.getsize(OUT) / 1024.0))


if __name__ == "__main__":
    main()
