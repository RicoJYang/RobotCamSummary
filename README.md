# RobotCamSummary

分析仿人机器人头部摄像头（Intel RealSense D435）视野与机械臂可达区域在桌面的重叠情况，用于确定最优的相机安装高度、俯仰角及躯干姿态。

---

## 硬件参数

| 硬件 | 型号 / 规格 |
|------|-------------|
| 深度相机 | Intel RealSense D435 |
| 分辨率（当前） | 640×480（H_FOV=55.5°，V_FOV=43.1°） |
| 机械臂 | AgileX NERO，7-DOF |
| 最大臂展 | 785 mm（含夹爪） |
| J1 偏转范围 | ±157° |

---

## 坐标系

```
z = 0        桌面（参考平面）
x 轴         向前（远离机器人）
y 轴         向左
x = -0.20 m  机器人正面 / 腰关节 / 相机 / 肩部的 x 坐标（直立时）
x =  0.00 m  桌近端
```

**直立时各关节位置：**
- 腰关节：(−0.20, 0)（俯视）
- 相机：(−0.20, 0, H_diff)
- 左肩：(−0.20, +W_s/2, H_diff − 0.15)
- 右肩：(−0.20, −W_s/2, H_diff − 0.15)

**前倾（φ）时各位置（绕腰部 y 轴旋转）：**
```
L      = d_ws + 0.15
x_cam  = -0.20 + L·sin(φ)
H_cam  = H_diff − L·(1 − cos φ)
x_sh   = -0.20 + d_ws·sin(φ)
H_sh   = (H_diff − 0.15) − d_ws·(1 − cos φ)
```

---

## 参数说明

| 参数 | 含义 | 扫描范围 |
|------|------|----------|
| H_diff | 直立时相机距桌面高度（m） | 0.40–0.85 m，步长 0.05 |
| θ | 相机在**世界坐标系**中的俯仰角（向下为正） | 25–75°，步长 5° |
| W_s | 两侧 J1 关节中心点间距（m），不含底座宽度 | 0.40–0.70 m，步长 0.05 |
| φ | 上身前倾角（°） | 0 / 10 / 20 / 30° |
| d_ws | 腰关节到肩关节的距离（m），决定前倾位移量 | 0.20 / 0.25 / 0.30 m |

**约束**：θ − φ ≥ 15°（相机相对机体仍朝向桌面）

**衍生量**（不单独扫描）：
- θ_body = θ − φ（相机相对机体的安装角）
- r_h = √(0.785² − H_sh²)（机械臂在桌面的水平最大伸展半径）

---

## 指标说明

| 指标 | 含义 |
|------|------|
| 可见操作面积 | 相机 FOV ∩ 机械臂可达区（m²，越大越好） |
| 臂展可见率 | 可见操作区 / 总臂展区 × 100%（越高越好） |
| 近端边长 | 重叠区平行桌近端的宽度（m，决定近桌操作能力） |
| 外接矩形 | 重叠区包络矩形的深度×宽度（m） |

---

## 项目结构

```
RobotCamSummary/
├── src/
│   └── geometry.py          # 核心几何函数（FOV投影、臂展计算、交叉面积）
├── scripts/
│   ├── full_sweep.py        # 5参数全量扫描，生成最优解报告（主脚本）
│   ├── lean_analysis.py     # 固定H=0.55m，分析前倾角φ和d_ws的影响
│   ├── table_figure.py      # 生成指定配置的4格俯视图及表格数据
│   ├── sweep.py             # 早期3参数扫描（H_diff×θ×W_s，不含前倾）
│   ├── annotated_by_hdiff.py # 按H_diff分组的标注俯视图
│   ├── measure_fov.py       # D435 FOV实测（需连接相机）
│   └── view_camera.py       # 实时查看D435视频流（需连接相机）
├── outputs/                 # 所有输出文件（自动生成，勿手动修改）
│   ├── full_sweep_results.csv   # 完整扫描结果（6440行）
│   ├── optimal_report.md        # 最优解汇总报告
│   ├── optimal_top_area.png     # 面积最大前5配置俯视图
│   ├── optimal_top_arm.png      # 臂展可见率最高前5配置俯视图
│   ├── optimal_by_phi.png       # 各前倾角最优配置对比
│   ├── table_figure.png         # 自定义4配置对比图
│   ├── heatmap_Ws*.png          # 各W_s下的(θ, H_diff)热力图
│   ├── topdown_Hdiff*_Ws*.png   # 各参数组合的俯视图
│   └── lean_analysis/           # 前倾分析专项图
└── CLAUDE.md                # 项目背景说明（供Claude Code使用）
```

---

## 快速开始

### 依赖安装

```bash
pip install numpy matplotlib pandas shapely
# 连接相机时额外需要：
pip install pyrealsense2 opencv-python
```

中文字体（Ubuntu）：
```bash
sudo apt install fonts-noto-cjk
```

### 1. 全参数扫描（主流程）

扫描所有参数组合，生成最优解报告和对比图：

```bash
cd /home/rico/workspace/methods/RobotCamSummary
python scripts/full_sweep.py
```

输出：
- `outputs/full_sweep_results.csv` — 完整数据，可用 Excel/pandas 进一步筛选
- `outputs/optimal_report.md` — 按面积、臂展率、各φ角分类的最优配置
- `outputs/optimal_top_area.png` / `optimal_top_arm.png` / `optimal_by_phi.png`

### 2. 指定配置对比图

修改 `scripts/table_figure.py` 顶部的参数后运行：

```bash
python scripts/table_figure.py
```

关键可调参数（文件头部）：
```python
theta = 50          # 相机俯仰角（世界系，°）
CONFIGS = [         # 每个配置：phi（前倾角）和 theta_eff（=theta+phi）
    dict(phi=0,  theta_eff=theta+0,  label="直立"),
    dict(phi=10, theta_eff=theta+10, label="前倾10°"),
    ...
]
H_DIFF = 0.55       # 相机高度（m）
W_S    = 0.40       # 肩宽（m）
D_WS   = 0.30       # 腰关节到肩部距离（m）
```

### 3. 前倾专项分析

固定 H_diff=0.55m、W_s=0.40m，分析各 φ 和 d_ws 组合的最优 θ：

```bash
python scripts/lean_analysis.py
```

输出至 `outputs/lean_analysis/`。

### 4. 实时相机视图

```bash
python scripts/view_camera.py   # 按 q 退出
```

### 5. 查询 CSV 数据（示例）

```python
import pandas as pd
df = pd.read_csv("outputs/full_sweep_results.csv")

# 筛选最优配置（面积最大）
best = df.sort_values("overlap_area", ascending=False).head(10)
print(best[["H_diff","theta","W_s","phi","d_ws","overlap_area","arm_pct","near_edge"]])

# 固定H和W_s，找最优θ
sub = df[(df.H_diff==0.55) & (df.W_s==0.40) & (df.phi==0)]
print(sub.sort_values("overlap_area", ascending=False).head(5))
```

CSV 列说明：

| 列名 | 说明 |
|------|------|
| H_diff | 相机高度（m） |
| theta | 世界系俯仰角（°） |
| W_s | 肩宽（m） |
| phi | 前倾角（°） |
| d_ws | 腰到肩距离（m） |
| x_cam | 前倾后相机 x 坐标 |
| H_cam | 前倾后相机高度 |
| H_sh | 前倾后肩高 |
| r_h | 机械臂水平最大半径 |
| overlap_area | 可见操作面积（m²） |
| arm_pct | 臂展可见率（%） |
| near_edge | 近端边长（m） |
| bbox_depth | 外接矩形深度（m） |
| bbox_width | 外接矩形宽度（m） |

---

## 关键结论

1. **最佳单配置**：H_diff=0.65m，W_s=0.40m，θ=65°，φ=20°，d_ws=0.30m
   → 可见操作面积 **0.3622 m²**，臂展可见率 **52.7%**

2. **最优θ规律**：对于 H_diff=0.55m，无论 φ 取何值，最优世界系俯仰角均约为 **55°**

3. **前倾收益**：前倾使相机和肩部同时下降并向前移动，r_h 增大，FOV 覆盖更近端区域。
   φ=0°→20° 面积提升约 3–5%；φ=30° 时收益趋于饱和。
   **注意**：若保持 θ_body（相机相对机体角）不变而增大 φ，θ 随之增大，FOV 趋向桌面中心，面积反而下降。

4. **d_ws 建议**：d_ws=0.30m 前移效果最显著，推荐作为前倾功能的设计值。

5. **W_s 建议**：W_s=0.40–0.45m 时两臂工作区与 FOV 重叠最优（W_s 指 J1 中心间距，不含底座宽度约 86mm）。
