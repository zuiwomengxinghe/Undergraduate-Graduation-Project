# 静态场景的后备规划与机身净空

单段规划保留 EGO-Planner 的均匀三次 B 样条接口。原版成功时，先执行项目的等时平滑。后备规划只接管选定的任务，每次都从原场景的起点、目标和初速度重新求解。任务编号只用于关联日志。

## 两种使用方式

1. **保留合格轨迹**。原版返回了样条、起终点位置误差各小于 0.20 m，且通过膨胀体素全段认证时，直接使用原有 `guard` 输出。其余任务调用 `solve`。正式集中 426 条直通轨迹的控制点及节点间隔保持原值。这一分支用于衡量规划覆盖率。
2. **保障机身净空**。在第一种方式上，用 `bodyClear` 检查每条直通轨迹与原始障碍实体的欧氏距离。不能确认全段大于 0.33 m 时同样调用 `solve`。仿真器的[机臂长和桨半径](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/uav_simulator/so3_quadrotor_simulator/src/dynamics/Quadrotor.cpp#L19-L28)分别为 0.26 m 和 0.062 m，球形包络半径 0.322 m 向上取整到厘米得到 0.33 m。

净空筛选只读取给定地图和当前样条。把每个节点跨转成三次 Bézier 曲线，计算控制点包围盒与所有未膨胀实体盒的最短距离。若此下界超过阈值就通过，否则二分该跨，最多 14 层。仅有已膨胀 GridMap 时可以改用 `bodyClearInflated`，在三轴分别追加 0.13、0.13、0.23 m 的盒形余量。这个保守接口在两组中分别标记 116、118 条，表中机身策略采用原始实体的欧氏筛选。

## 求解过程

- [地图](scene.hpp)采用和 [EGO 批测](../extension/benchmark.cpp)一致的 0.1 m 体素。实体边界落在体素面上，沿 x、y、z 各膨胀 2、2、1 格。离线查询直接使用这些体素的并集。
- [路径搜索](planner.cpp)先检查直连，再在起点对齐的三维点阵上用 26 邻域加权 A* 搜索，启发权重 1.20。引导线首档步长 0.25 m，距膨胀体素额外留出 0.33 m。必要时用 0.20、0.10 m 步长和 0.31、0.27 m 余量重试。每条边检查整个包围盒，之后用可见性检测删去多余折点。
- **曲线与时间**。按弧长重采样，起止各用 20% 的归一化时间加减速，转弯附近加密。设节点间隔为 $h$，头三个控制点为 $s-hv_0,s,s+hv_0$，尾三个均为目标 $g$。初末加速度为零，保留初速度，终点静止。内部控制点最小化三阶差分平方和与偏离引导点平方和的加权和。解对 $h$ 呈仿射关系，增大 $h$ 时直接更新控制点。按一阶、二阶和三阶导数控制点的范数上界，分别限制新轨迹的速度、加速度和加加速度为 2 m/s、3 m/s²、15 m/s³。
- **全段检查**。成轨后按膨胀体素外再加 0.23 m 的标准检查整条样条。碰到无法认证的节点跨时，依次增加拟合权重或细化控制点。成功轨迹可直接传入 `ego_planner::UniformBspline(plan.q, 3, plan.h)`。

## 记录与复核

正式集每类使用种子 1001–1100。完成后备求解器设计后固定参数，在独立种子 2001–2100 上再次运行上游程序。每组五类各 100 个问题，上游和后备的计时均逐题重复 7 次。相同任务的重复调用只计一个样本。

| 数据与策略 | 直通 | 无输出补救 | 全段未认证补救 | 近障补救 | 合格 | 最小实体净距 / m | 低于 0.33 m | 轨迹时长中位数 / s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 正式集，保留合格轨迹 | 426 | 49 | 25 | 0 | 500 | 0.114516 | 71 | 4.513 |
| 正式集，保障机身净空 | 355 | 49 | 25 | 71 | 500 | 0.330503 | 0 | 4.586 |
| 新种子，保留合格轨迹 | 426 | 53 | 21 | 0 | 500 | 0.136159 | 65 | 4.509 |
| 新种子，保障机身净空 | 361 | 53 | 21 | 65 | 500 | 0.334802 | 0 | 4.595 |

| 新生成部分 | 条数 | 航程中位数 / m | 时长中位数 / s | 最小实体净距 / m | 额外求解中位数 / ms |
|---|---:|---:|---:|---:|---:|
| 正式集，基础补救 | 74 | 8.867 | 6.585 | 0.436997 | 0.442 |
| 新种子，基础补救 | 74 | 8.988 | 6.425 | 0.440618 | 0.383 |
| 正式集，机身策略新增 | 71 | 8.483 | 6.059 | 0.406441 | 0.280 |
| 新种子，机身策略新增 | 65 | 8.504 | 6.238 | 0.428480 | 0.274 |

计时范围为已备好地图上的 `solve`，含搜索、拟合、调整时长和认证。每题先取 7 次中位数，再跨任务取中位数。上表为静态参考轨迹的结果。后备分支允许改变时长，等时平滑对照仍沿用原 426 对。

![柱林、错位双门及悬空障碍的轨迹与净距变化](../results/figures/recovery_examples.png)

图中各取后备时长最接近所在子组中位数的一例。第一行来自 41 个原规划无输出的柱林任务，图示位置的轨迹高度为 3.35 m，高于 2.80 m 的柱顶。第二行来自 14 个全段未认证的双门任务。第三行来自 10 个触发机身筛选的垂向绕障任务。右列的时间按各自样条时长归一化，圆点标出最小净距。用 `python3 -B recovery/illustrate.py` 可从归档重画。

[正式集](../results/recovery/test/)引用[原始输入](../results/test/)，[新种子](../results/recovery/holdout/)自带场景和 EGO 测量记录。两个目录的后备结果结构一致。

- `trials.csv.gz` 记录基础补救的计时、搜索诊断、引导点及新样条。控制点按 x、y、z 依次展开，仅在第 0 次保存。
- `checks.csv.gz` 保存直通轨迹的 0.33 m 筛选结果。机身策略只在 `extra_trials.csv.gz` 另存新增轨迹。
- `cases.csv` 按题列出第一种方式的结果。`additional.csv` 列出第二种方式替换的条目。`spline_sha256` 对原始间隔字符串、换行字符和控制点字符串依次计算摘要。`summary.csv` 中 `all` 与 `clearance_policy` 对应两种方式。
- `grid.csv.gz` 给出原版 GridMap 和 UniformBspline 的复查日志。三维前缀和快照重求的 284 条新轨迹均与归档的 $h,Q$ 逐值相同。每题独立建图并重求一次，正式集和新种子快照耗时中位数为 3.191、3.268 ms，求解中位数为 0.440、0.441 ms。地图不变时快照可复用。

## 复现

在项目根目录执行。已有归档可直接用 Python 3、NumPy、SciPy、pandas 复核。脚本从导数样条获得速度上界 $V$，用区间中点净距减去 $V$ 乘以半区间时长得到全段下界，必要时再二分。同时对[各段距离多项式](../analysis/distance_check.py)求驻点，独立复算最小净距和 0.33 m 筛选结果。

```bash
python3 -B recovery/check.py results/recovery/test
python3 -B recovery/check.py results/recovery/holdout
```

用 CMake、GCC 和 Eigen 重新生成正式集两种结果，也可对两份归档的全部新控制点逐值复查。

```bash
WORK=$(mktemp -d)
cmake -S recovery -B "$WORK/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$WORK/build" -j 2
(cd "$WORK/build" && ctest --output-on-failure)
BIN="$WORK/build/recover_bench"
SCREEN="$WORK/build/clearance_bench"
python3 -B recovery/run.py "$BIN" "$WORK/test" --clearance "$SCREEN"
python3 -B recovery/check.py "$WORK/test" --write
python3 -B recovery/check.py results/recovery/test --binary "$BIN"
python3 -B recovery/check.py results/recovery/holdout --binary "$BIN"
```

已按[主项目说明](../README.md)构建 ROS 工作区时，可继续采集新种子并复查上游接口。脚本各自启动私有 ROS master。

```bash
source ~/ego_ws/devel/setup.bash
python3 -B recovery/run.py "$BIN" "$WORK/holdout" --new-seeds --clearance "$SCREEN"
cmake -S recovery -B "$WORK/ros" -DCMAKE_BUILD_TYPE=Release -DUGP_ROS_CHECK=ON
cmake --build "$WORK/ros" --target recover_grid -j 2
python3 -B recovery/ros_check.py "$WORK/ros/recover_grid" "$WORK/test"
python3 -B recovery/ros_check.py "$WORK/ros/recover_grid" "$WORK/holdout"
python3 -B recovery/check.py "$WORK/holdout" --write
```

按需读取全部样条时，`body=False` 选择第一种方式，`body=True` 选择第二种方式。

```python
from pathlib import Path
import numpy as np
from recovery.run import selected_plans

for scene, reason, guard, final in selected_plans(
        Path("results/test"), Path("results/recovery/test"), body=True):
    h = float(final["h"])
    q = np.fromstring(final["controls"], sep=" ").reshape(-1, 3)
    duration = (len(q) - 3) * h
```
