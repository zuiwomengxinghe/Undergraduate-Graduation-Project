# 基于 EGO-Planner 的无人机轨迹规划仿真与改进

[中文论文（Word）](deliverables/基于EGO-Planner的无人机轨迹规划仿真与改进.docx) · [中文讲解视频（MP4）](deliverables/EGO-Planner仿真对比.mp4) · [三维交互回放](tools/review/README.md) · [中文结果表](results/flights_zh.csv) · [数据字典](results/README.md)

本项目从源码复现了 [ZJU-FAST-Lab 的 EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5)。在原始 `run_in_sim.launch` 点云地图上，四旋翼发布 13 条样条，用 13.415 s 到达目标，末端位置误差为 8.61 mm。仿真平台是 WSL2 中的 Ubuntu 20.04 与 ROS Noetic。原版通过反弹优化修正碰撞区间，改进版还会平滑已有轨迹、沿局部点云选路，并在连续转弯时重新拟合样条。

**主要结果。** 在[八张复杂点云地图](results/figures/complex_maps.png)的 32 对飞行中，两组全部抵达。原版有 2 次桨盘相交，转弯引导版 32 次均通过几何复核。改进版平均快 0.84 秒，位置跟踪误差从 7.27 厘米降至 3.79 厘米。单独看弯道密集的噪声 305，改进版平均多用 7.40 秒。

![三维飞行回放，橙色为原版，绿色为改进版。下方是两组里程计速率与重规划时刻](results/figures/replay_3d.png)

**先看仿真。** 下载仓库后，在装有 Python 3 的 Windows 电脑上双击 [start.cmd](tools/review/start.cmd)。也可在项目根目录运行 `python3 tools/review/server.py`，打开终端所示地址。建议先看“八图对照”的柱环 360，再选“六图对照”的噪声 127 第 3 对，拖动时间轴到 25 s 观察两条路线在哪里分开。下方曲线可切换为速率、飞行高度、距终点或累计积分。回放使用本地归档，启动时无需 ROS。也可以直接播放带讲解的[对比视频](deliverables/EGO-Planner仿真对比.mp4)。前 2 分钟展示密集柱环、噪声地图、通道阻塞和终点绕行。02:00 起用五分之一速回放近障制动，02:22 起展示原生 RViz 录屏。

## 改了哪些环节

| 环节 | 原版与新增处理 | 代码 |
| --- | --- | --- |
| 原版复现 | 接收局部点云和里程计。对 B 样条的碰撞区间搜索引导路径，生成排斥方向，再做反弹优化和时间调整 | [上游子模块](external/ego-planner) · [原始试飞](scripts/stock_demo.py) |
| 等时约束平滑 | 固定结点间隔和两端运动状态。锁定近障控制点，约束各阶差分，再通过 Bézier 细分检查变化区间 | [接入](extension/online.hpp) · [约束求解](extension/active_set.cpp) · [几何检查](extension/spline.cpp) |
| 静态任务后备规划 | 原版没有合格输出时，用 26 邻域 A* 重新选路，拟合样条并调整时间。可另外要求全段中心净距超过 0.33 m | [方法与复核](recovery/README.md) |
| 复杂点云在线引导 | 累积 5 m 感知范围内的局部观测，按速度方向与近障代价选择短程目标，调用原版反弹规划器。在连续转向处增加带导数约束的拟合分支 | [滚动规划](extension/route_node.cpp) · [搜索](extension/route_grid.hpp) · [转弯拟合](extension/bend.hpp) |
| 终点短路径 | 接近终点时直接拟合至静止状态，按真实点云坐标检查样条到立方体的欧氏距离。遇阻时继续搜索 | [在线检查](extension/terminal.hpp) · [离线复验](analysis/terminal.py) |
| 变步长搜索 | 在距目标 12 m 以内发现大幅绕路时，用 0.1 m 步长重搜，路线至少缩短 10% 才采用 | [选择条件](extension/route_grid.hpp) · [路径复算](analysis/resolution.py) |
| 跟踪包络 | 按八图试验的水平误差和姿态设置圆柱形包络，计算每个网格到新观测体素的间距 | [占据更新](extension/route_grid.hpp) · [参数与相交复核](analysis/envelope.py) |
| 垂向分层与制动 | 沿高度将每格分成 20 层，保留可用的狭窄通道。若前方出现新障碍且更新失败，则尝试沿当前状态减速至静止，后续规划可以提前接续 | [高度检查](extension/layers.hpp) · [制动](extension/brake.hpp) · [复算](analysis/intervention.py) |

平滑指标借鉴 [Wang 等关于最小控制代价轨迹的研究](https://doi.org/10.1109/TRO.2022.3160022)，实现使用 EGO-Planner 的三次均匀 B 样条。原理与对照见 [EGO-Planner 论文](https://doi.org/10.1109/LRA.2020.3047728)和 [Fast-Planner 论文](https://doi.org/10.1109/LRA.2019.2927938)。

## 结果怎么读

用 $J=\int_0^T\lVert p^{(3)}(t)\rVert^2\,dt$ 衡量加加速度平方积分。对每个任务计算 $100(1-J_{\rm new}/J_{\rm base})$ 后等权取平均。闭环只累加每条参考样条生效到被替换或结束之间的部分。抵达次数和桨盘几何检查计入全部试飞，用时、积分、跟踪误差按双方都抵达的任务配对。

| 试验 | 双方均抵达或局部均合格 | 积分降低 | 逐对平均降幅 |
| --- | ---: | ---: | ---: |
| 正式局部任务，固定时长 | 426 / 500 | 423 | 19.65% |
| 典型场景主试验 | 18 / 18 | 18 | 25.18% |
| 扩大保护余量 | 18 / 18 | 16 | 19.17% |
| 独立复跑 | 18 / 18 | 18 | 25.58% |
| 水平膨胀增加到每侧 4 格 | 18 / 18 | 18 | 30.12% |
| 四图等时平滑初试 | 4 / 4 | 3 | 1.09% |
| 六图短程引导 | 23 / 24 | 23 | 49.21% |
| 八图转弯引导 | 32 / 32 | 32 | 67.84% |
| 交换起终点 | 8 / 8 | 8 | 67.54% |
| 终点短路径复验 | 7 / 8 | 7 | 53.86% |
| 变步长反向 | 5 / 8 | 5 | 45.29% |
| 变步长正向 | 7 / 8 | 7 | 51.13% |
| 整格包络反向 | 3 / 8 | 3 | 26.29% |
| 垂向分层与制动反向 | 8 / 8 | 8 | 40.94% |
| 整格包络正向 | 16 / 16 | 15 | 53.57% |
| 垂向分层与制动正向 | 16 / 16 | 16 | 59.09% |

**静态任务。** [正式集](results/test/summary.csv) 500 项中，原版有 426 项通过端点和全段检查。等时平滑保留 426 项合格结果，423 项积分下降，3 项保持原样。降幅的任务级自助法 95% 区间为 18.28% 至 21.09%，额外耗时中位数为 0.245 ms。后备规划接管其余 74 项。更换全部种子后，第二批也从 426 项提高到 500 项。启用机身筛选再替换两批中的 71 项和 65 项，1 000 条轨迹的最小中心净距为 0.3305 m。

**典型场景。** 交错立柱、双门和低墙各飞 6 对。主试验平滑后最小中心净距均值减小 5.44 cm。根据两次低墙越障的桨盘相交记录，将两种方法的地图水平膨胀参数同时改为 0.322 m，即每侧 4 格。随后 36 次飞行均抵达并通过采样姿态复核，最小中心净距均值增加 0.48 cm。

**复杂场景。** 上游的三维噪声与随机柱环生成器提供 8 张地图。每个任务的起终点相距 31.70 至 36.38 m。[四图初试](results/complex_pilot/pairs.csv)中，单独采用等时平滑的逐对平均降幅为 1.09%，其中噪声 211 的积分增加了 29.08%。随后在局部轨迹生成前加入引导路径搜索。六图短程引导版 24 次均抵达，原版 23 次抵达。在[噪声 127 的第 3 对飞行](results/figures/guide_timeout.png)中，原版停在距目标 4.28 m 处，改进版经侧方通道绕行后抵达。

**八图转弯引导。** 两组都在时限内完成了 32 次飞行。改进后[抵达且通过机体几何复核](results/complex/pairs.csv)的次数从 30 次增加到 32 次。平均用时从 25.60 s 减至 24.76 s，位置跟踪均方根误差均值从 7.27 cm 降至 3.79 cm。21 对飞得更快。将每对的有效轨迹时长换算为相同值，仍有 24 对的积分下降。[交换起终点](results/reverse/pairs.csv)后，双方的 8 次飞行都通过几何复核，改进版在噪声 127 上出现折返，8 对平均多用 2.10 s。

**终点短路径。** 在[噪声 305](results/figures/terminal.png) 的两轮飞行中，首次进入目标 3.8 m 范围后的平均用时从 9.20 s 缩短至 5.24 s。噪声 181 触发一次短接，平均用时从 4.01 s 增至 4.62 s。第二轮中，原版有一次停在离目标 2.73 m 处，改进版 8 次均抵达并通过几何复核。

**变步长与跟踪余量。** 对噪声 127 的[同一参考状态](results/figures/resolution.png)，0.2 m 步长搜索得到的折线长 22.23 m，换用 0.1 m 步长缩短到 10.37 m。两张噪声地图上的正反向复验共 16 次改进飞行均抵达，其中 15 次通过几何复核。在[出现相交的时刻](results/figures/envelope.png)，机体沿侧向偏离 5.89 cm，桨盘与体素相交约 7.61 mm。按之前 32 次飞行的跟踪与姿态记录，取水平半径 44.2 cm、垂向半高 18 cm 的圆柱包络。

**垂向分层与制动。** 整格判定使噪声 127 的四次反向飞行都绕行超时，噪声 305 另有一次未能接续轨迹。将每个网格沿高度分为 20 层，并在更新受阻时尝试制动。改进组[抵达且通过几何检查的次数](results/layers_reverse/pairs.csv)从上一轮 3 / 8 增至 8 / 8。同轮原版为 6 / 8。两组平均跟踪误差从 10.04 cm 减至 5.33 cm，分层制动版平均多用 6.75 s。按相同有效时长换算，8 对中有 1 对的积分降低。这批反向试验的四次[实际制动](results/engineering/brake_events.csv)均在 0.55 s 左右切换到后续样条，制动期间最小桨毂包围球余量为 24.81 cm。

**八图包络复验。** [整格包络](results/envelope/pairs.csv)与本轮原版各完成 16 次飞行，32 次均通过几何复核。改进版每一对的跟踪误差都较小，均值从 6.83 cm 降至 4.21 cm。9 对用时缩短，噪声 127 和 305 分别平均多用 23.63 s 和 12.66 s，全组平均多用 3.42 s。

[分层版](results/layers/pairs.csv)在噪声 127 的平均航程从整格版的 57.57 m 降到 39.78 m，平均用时从 45.79 s 降到 29.72 s。与分层版同轮的原版和改进版各有 16 次通过。跟踪误差均值从 6.88 cm 降至 4.34 cm，10 对更快，平均多用 0.27 s。按有效时长换算后，12 对的积分下降，其余 4 对集中在噪声 127 和 305。受这两图绕行影响，等时换算后的逐对积分变化中位数为降低 65.89%，均值为增加 8.66%。

**相邻采样之间的运动。** 15 组共 212 对飞行，按里程计姿态检查，17 次检出相交。对其余 407 次，在相邻样点间按直线插值位置、按旋转短弧插值姿态。390 次由位移上界直接排除相交，17 次细分复核后通过。[八图主试验](results/figures/swept.png)的 32 次转弯引导飞行中，计入帧间运动后，桨毂包围球余量的最小下界为 3.70 cm。分层版正向 16 次的最小下界为 6.69 cm。[逐次结果](results/engineering/swept.csv)可按组名和任务编号查询。

![四幅三维噪声地图与四幅随机柱环地图](results/figures/complex_maps.png)

## 本机环境与运行

本机使用 WSL2、Ubuntu 20.04.5 LTS、ROS Noetic、GCC 9.4、Eigen 3.3.7、PCL 1.10 与 Python 3.8。规划、SO(3) 四旋翼动力学和点云感知运行在 CPU 上。录屏使用 Xvfb、RViz 和 FFmpeg。版本信息见[构建记录](results/engineering/build.json)。

发行版存储目录为 `D:\Linux\Undergraduate Graduation Project`。本机 WSL 对带空格的注册名返回无效参数，实际注册名使用连字符。用 PowerShell 进入本项目专用环境。

```powershell
wsl.exe -d Undergraduate-Graduation-Project -u ugp --cd /home/ugp/project
```

`~/project` 链接到 Windows 项目，`~/ego_ws` 已完成编译。在 Linux 终端中，以下命令可逐项执行。

```bash
# 从归档重建指标、配对统计、几何复核与视频清单
python3 scripts/verify.py

# 按表号将 Word 论文中的实验数值与归档逐格核对
python3 tools/check_report.py

# 重新计算论文附录 B 的单柱任务
python3 analysis/figures.py --case pillar_1054

# 快速检查 15 项局部任务和一对交错立柱飞行
work=$(mktemp -d)
bash scripts/reproduce.sh smoke "$work/run"

# 打开本次试飞的三维回放，复制终端显示的地址到浏览器，按 Ctrl+C 结束
python3 tools/review/server.py --results "$work/run/archive" --port 0

# 在同一份随机柱环点云上分别运行原版和转弯引导版
bash scripts/run.sh flight forest360 base "$work/forest360_01_base" --inflation .322 --timeout 58
bash scripts/run.sh flight forest360 guard "$work/forest360_01_guard" \
  --inflation .322 --timeout 58 --guided --bend --pad .03
python3 analysis/complex_metrics.py "$work" --maps results/complex/maps
python3 analysis/guidance.py "$work"

# 交换噪声 305 的起终点，测试垂向分层与近障制动
bash scripts/run.sh flight perlin305 guard "$work/reverse/perlin305_01_guard" \
  --reverse --inflation .322 --timeout 58 --pad .03 \
  --guided --bend --adaptive --envelope --layered
```

每次试飞使用独立的 ROS master，输出路径选新目录。查看感知点云与控制点、重新录制对比视频的方法见[绘图和录屏](tools/video/README.md)。

## 从新环境复现

在独立的 Ubuntu 20.04 amd64 环境中执行。安装使用系统 APT 与 ROS 1 软件源，需要管理员权限。克隆时带上子模块，固定上游提交为 `bfda51284c8c1b476043255a8145ef925a3778a5`。

```bash
git clone --recurse-submodules https://github.com/zuiwomengxinghe/Undergraduate-Graduation-Project.git
cd Undergraduate-Graduation-Project
sudo bash scripts/install.sh
export UGP_WS="$HOME/ego_ws"
JOBS=5 bash scripts/build.sh
bash scripts/reproduce.sh smoke
```

[构建程序](scripts/assemble.py)在独立 catkin 工作区准备源码，保留原始子模块。常规构建包含原版、等时平滑、点云引导与批测节点，自动执行 763 项数值与几何检查、252 项转弯拟合检查、20 项终点检查、48 006 项跟踪包络检查、116 004 项垂向分层检查和 3 004 项制动检查。两种方法在常规工作区共用修正定时器生存期的点云渲染器。

上游原始启动文件的独立复现使用单独的工作区。下面的子 Shell 在结束后恢复当前 ROS 环境。

```bash
(
  export UGP_WS="$HOME/stock_ws"
  JOBS=5 bash scripts/build.sh --vanilla
  source "$UGP_WS/devel/setup.bash"
  python3 scripts/stock_demo.py "$(mktemp -d)/stock"
)
```

用 `bash scripts/reproduce.sh 模式` 选择一批试验。脚本默认在 Linux 主目录下创建新文件夹，退出时显示数据位置。完整参数见 [protocol.json](config/protocol.json)。

| 模式 | 内容 |
| --- | --- |
| `smoke` | 局部快速检查与一对典型场景试飞 |
| `primary`、`supplement`、`footprint` | 主试验、增大近障保护余量、两组同步扩大地图膨胀，各 36 次飞行 |
| `replication` | 在新工作区重新编译，独立复跑 36 次典型场景飞行 |
| `recovery` | 复算正式集后备轨迹，生成第二批种子，检查机身净距与上游接口 |
| `pilot-cloud`、`guide`、`complex` | 上游点云的初步试验、六图短程引导、八图转弯引导，分别 8、48、64 次飞行 |
| `reverse` | 交换八张点云的起点和终点，16 次飞行 |
| `terminal` | 噪声 305 与 181 的终点短路径复验，16 次飞行 |
| `adaptive-reverse`、`adaptive` | 噪声 127 与 305 的变步长搜索，交换起终点和原方向各 16 次飞行 |
| `envelope-reverse`、`envelope` | 加入机体包络后在两张反向地图和八张正向地图上复验，分别有 16 次和 32 次飞行 |
| `layers-reverse`、`layers` | 加入垂向分层与制动，反向两图和正向八图分别 16 次和 32 次飞行 |
| `full` | 调参、正式局部任务、四批典型场景、后备规划与十一批复杂点云。完成 212 对飞行后生成中文表格和帧间几何复核表 |

独立复跑将 `UGP_WS` 设置在当次输出目录下的 `replication_ws`，编译和执行完毕后恢复原设置。闭环飞行会随传感消息到达和进程调度发生变化。局部任务可在全新的工作区按控制点逐值复核。

```bash
work=$(mktemp -d)
bash scripts/run.sh bench test "$work/test" --repeats 1
python3 scripts/verify.py --compare-test "$work/test"
```

## 目录与许可

[config](config) 保存参数与 RViz 配置，[scripts](scripts) 负责构建和记录，[extension](extension) 与 [recovery](recovery) 包含改进算法和测试，[analysis](analysis) 负责计算和绘图，[results](results) 提供归档及复算入口，[tools](tools) 包含三维回放和视频制作工具。[deliverables](deliverables) 中保留一份可编辑论文和一份讲解视频。

代码采用 [GNU GPL v3](LICENSE)。上游代码遵循[原项目许可](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/LICENSE)。论文沿用学校模板，个人资料、签名和授权选项留空，致谢说明了 AI 辅助的范围。
