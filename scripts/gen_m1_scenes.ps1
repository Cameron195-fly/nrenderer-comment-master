# 生成 M1（多种光源 + 面积光软阴影）的示例场景
#
# 为什么用脚本生成：8 个场景共用同一套 Cornell 盒子几何，只有光源块不同。
# 手写 8 份几乎一样的 .scn 容易改错且无法追溯，生成器保证了"几何完全一致、
# 只变光源"这个对比前提。
#
# 用法：pwsh -File scripts/gen_m1_scenes.ps1

$ErrorActionPreference = "Stop"

$repoRoot = Split-Path -Parent $PSScriptRoot
$outDir   = Join-Path $repoRoot "resource"

# ---------------------------------------------------------------------------
# 几何：相机固定在原点看向 +z（FOV 40°，aspect 1），房间是 x,y ∈ [-1,1]、z ∈ [1,4]。
# 因此所有尺寸都用「米」这个量级的单位，和框架里 pt_glass.scn 的厘米尺度不冲突
# ——两者只是场景比例不同，渲染器不关心。
# ---------------------------------------------------------------------------
$geometry = @'
# ---- 房间：五个平面（朝内法线），前面 z=1 开口给相机 ----
Begin Model
Model Room

Plane LeftWall Red
N 1 0 0
P -1 -1 1
U 0 2.5 0
V 0 0 3

Plane RightWall Green
N -1 0 0
P 1 -1 1
U 0 2.5 0
V 0 0 3

Plane Floor White
N 0 1 0
P -1 -1 1
U 2 0 0
V 0 0 3

Plane Ceiling White
N 0 -1 0
P -1 1.5 1
U 2 0 0
V 0 0 3

Plane BackWall White
N 0 0 -1
P -1 -1 4
U 2 0 0
V 0 2.5 0

End

# ---- 三个球：漫反射白球 / 镜面球 / 玻璃球，都坐在地面上 (y = -1 + R) ----
Begin Model
Model Objects

Sphere BigSphere White
N 0 0 1
P -0.42 -0.55 3.00
R 0.45

Sphere MirrorSphere Mirror
N 0 0 1
P 0.48 -0.62 3.10
R 0.38

Sphere GlassSphere Glass
N 0 0 1
P 0.05 -0.80 2.60
R 0.20

End
'@

$materials = @'
Begin Material

Material White
Prop diffuseColor RGB 0.73 0.73 0.73

Material Red
Prop diffuseColor RGB 0.63 0.065 0.05

Material Green
Prop diffuseColor RGB 0.14 0.45 0.091

# 类型 3 = 导体（纯镜面）
Material Mirror 3
Prop reflect RGB 0.95 0.95 0.95

# 类型 2 = 透明介质
Material Glass 2
Prop ior Float 1.5
Prop absorbed RGB 0.95 0.98 0.95

End
'@

# ---------------------------------------------------------------------------
# 光源块
# ---------------------------------------------------------------------------

# 矩形面积光：边长 $size，居中在 (0, 0.98, 2.40)，法线朝下
function Area-Light([double]$size, [double]$radiance) {
    $half = $size / 2.0
    $inv = [string]::Format([cultureinfo]::InvariantCulture, "{0:0.0###}", $radiance)
    return @"
# 面积光：边长 $size，辐亮度 $inv（单面发光，法线朝下）
Begin Light
Area TopLight
IRV $inv $inv $inv
P $(-$half) 1.48 $(2.40 - $half)
U $size 0 0
V 0 0 $size
End
"@
}

# 点光源：放在面积光中心，用于「硬阴影 vs 软阴影」对照
function Point-Light([double]$intensity) {
    $inv = [string]::Format([cultureinfo]::InvariantCulture, "{0:0.0###}", $intensity)
    return @"
# 点光源：位于面积光中心。注意点光源沿用实验三约定，没有距离衰减
Begin Light
Point TopLight
IRV $inv $inv $inv
P 0 1.48 2.40
End
"@
}

# 平行光：硬阴影 + 无距离衰减，模拟太阳
# 环境贴图光源（大作业 A1 · M2）：路径相对于本 .scn 所在目录
function Ambient-EnvMap([string]$textureRel) {
    return @"
Begin Ambient
Type EnvironmentMap
MapTexture $textureRel
End
"@
}

function Directional-Light {
    return @'
# 平行光：D 是光的传播方向（渲染器内部会取反得到指向光源的方向）。
# 注意房间是封闭的，光必须从 z=1 的开口方向射进来（D 的 z 分量为正），
# 否则所有阴影光线都会撞到墙上，整幅图全黑。
Begin Light
Directional Sun
IRV 1.20 1.17 1.10
D 0.30 -0.50 1.00
End
'@
}

# 聚光灯：点光源 + 锥形衰减
function Spot-Light {
    return @'
# 聚光灯：hotSpot 内全亮，hotSpot→fallout 用 smoothstep 平滑过渡
Begin Light
Spot TopSpot
IRV 0.9 0.87 0.82
P 0 1.45 2.40
D 0 -1 0
HotSpot 0.35
Fallout 0.55
End
'@
}

# ---------------------------------------------------------------------------
# 生成
# ---------------------------------------------------------------------------
$header = @'
# 由 scripts/gen_m1_scenes.ps1 生成，请勿手工修改（改参数请改脚本后重跑）
# 场景说明见 doc/M1_多种光源与软阴影.md
# 相机（.scn 不支持相机块）：点 UI 的 "Cornell Box Camera Preset"
#   position (0,0,0) / lookAt (0,0,1028) / fov 40 / aspect 1 / aperture 0
'@

$scenes = [ordered]@{
    # 主场景：标准 0.7 边长面积光
    "ray_tracing_area.scn" = (Area-Light -size 0.70 -radiance 9.4)

    # 半影递进系列：唯一变量是面积光边长。
    # 辐亮度按 1/边长^2 缩放，使"总光通量"保持不变 —— 否则光源越大图越亮，
    # 曝光一变就看不出半影本身在变宽（这是经典半影实验的常见坑）。
    "ray_tracing_area_s1.scn" = (Area-Light -size 0.20 -radiance 115.15)
    "ray_tracing_area_s2.scn" = (Area-Light -size 0.60 -radiance 12.795)
    "ray_tracing_area_s3.scn" = (Area-Light -size 1.20 -radiance 3.199)
    "ray_tracing_area_s4.scn" = (Area-Light -size 2.00 -radiance 1.1515)

    # 对照：同位置点光源（硬阴影）
    "ray_tracing_point_light.scn" = (Point-Light -intensity 0.7)

    # 环境贴图 + 面积光：IBL 与直接光混合（M2 主场景）
    "ray_tracing_ambient_ibl.scn" = ((Ambient-EnvMap -textureRel "textures\wallhaven-8o77d1.jpg") + "`n" + (Area-Light -size 0.70 -radiance 9.4))

    # 只有环境贴图、没有任何光源：纯 IBL（M2 对照场景）
    "ray_tracing_ibl_only.scn" = (Ambient-EnvMap -textureRel "textures\wallhaven-8o77d1.jpg")

    # 另外两类光源
    "ray_tracing_directional.scn" = (Directional-Light)
    "ray_tracing_spot_light.scn"   = (Spot-Light)
}

foreach ($name in $scenes.Keys) {
    $path = Join-Path $outDir $name
    $content = $header + "`n`n" + $materials + "`n" + $geometry + "`n" + $scenes[$name] + "`n"
    # 统一用无 BOM 的 UTF-8 + LF，避免和框架里 GBK 保存的旧文件混在一起
    [System.IO.File]::WriteAllText($path, $content, (New-Object System.Text.UTF8Encoding($false)))
    Write-Host ("生成 {0}  ({1} 字节)" -f $name, (Get-Item $path).Length)
}

Write-Host ""
Write-Host ("完成：{0} 个场景 -> {1}" -f $scenes.Count, $outDir)
