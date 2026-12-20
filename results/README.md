# 实验记录与数据字典

入口为仓库根目录的 `python3 scripts/verify.py`。复核在临时目录中重建场景、指标、统计和视频清单，原始数据保持不变。用 `python3 analysis/independent_check.py results/test` 可只用 NumPy 和标准库复核局部对照。完整代码入口见[项目首页](../README.md)。

用 `python3 tools/check_report.py` 可以把 Word 论文中 26 张表的 679 个数值与归档对照。程序从文档中读取表号和显示精度，将单位统一后逐格检查。运行时可以在命令后加上修改后的 DOCX 文件路径。程序只读取文件，发现差异时会给出表号、数据行、列和对应的归档值。

## 记录索引

| 目录或文件 | 实验单位与用途 |
| --- | --- |
| [stock](stock/summary.json) | 未改动的上游随机地图启动文件，单独记录一次飞行 |
| [pilot](pilot/summary.csv) | 100 项调参任务，88 对合格，7 档正则系数 |
| [test](test/summary.csv) | 500 项正式局部任务，426 对合格，含模块消融 |
| [flights](flights/pairs.csv) | 闭环主试验，保护余量 0.23 m，每场景 6 对 |
| [reserve](reserve/pairs.csv) | 补充试验，保护余量 0.43 m，重新运行两种方法 |
| [replication](replication/pairs.csv) | 交付版本的独立复跑，保持主试验参数，单独汇总 |
| [footprint](footprint/pairs.csv) | 两种方法都将点云地图的水平膨胀从每侧 2 格改为 4 格，各场景 6 对 |
| [recovery](../recovery/README.md) | 正式集与新种子各 500 项任务，后备求解及 0.33 m 机身净距筛选 |
| [complex/maps](complex/maps) | 两种上游生成器的八份原始点云及选点信息 |
| [complex_pilot](complex_pilot/pairs.csv) · [complex_guide](complex_guide/pairs.csv) | 4 对等时平滑初试、24 对短程引导 |
| [complex](complex/pairs.csv) · [reverse](reverse/pairs.csv) | 32 对转弯引导及 8 对交换起终点复验 |
| [terminal](terminal/approach.csv) | 8 对终点短路径复验及对应的离线试算 |
| [adaptive_reverse](adaptive_reverse/pairs.csv) · [adaptive](adaptive/pairs.csv) | 变步长反向与正向复验，各 8 对飞行 |
| [envelope_reverse](envelope_reverse/pairs.csv) · [envelope](envelope/pairs.csv) | 机体包络复验，反向 8 对、正向 16 对 |
| [layers_reverse](layers_reverse/pairs.csv) · [layers](layers/pairs.csv) | 垂向分层与近障制动，反向 8 对、正向 16 对 |
| [flights_zh.csv](flights_zh.csv) | 中文表头，15 组共 212 对飞行 |
| [captures](captures) | 独立演示飞行的样条、里程计、指令和录屏来源信息 |
| [SHA256SUMS](SHA256SUMS) | 压缩日志、数据表、数值地图与 JSON 记录的 SHA-256 校验清单 |
| [engineering](engineering) | 构建证据、点云进程退出状态及独立定时器对照 |
| [figures](figures) | 中文程序绘图、示意图和独立采集的 RViz 画面 |
| [replay.json](replay.json) · [profiles](profiles) | 视频清单与两组等时局部轨迹及一组后备轨迹的采样值 |

### 上游复现

独立工作区用 `--vanilla` 构建。[记录脚本](../scripts/stock_demo.py)核对上游启动文件和规划管理器，运行 `roslaunch ego_planner run_in_sim.launch`。地图种子为 127，起点为 (−18, 0, 0) m，目标为 (0, −2, 1) m。原版发布 13 条样条，13.415 s 达到稳定条件，航程 19.425 m，最终位置误差 8.61 mm。该记录的时间以目标发布为零点，单位为纳秒。`map.npz` 用压缩位图存储三维点云，`summary.json` 记录回算方式、文件摘要和退出状态。到云点的最近距离不能直接和对照试验的实体盒表面距离互换。

### 局部任务

执行 `python3 analysis/figures.py --case pillar_1054`，可从控制点复算附录 B 的示例并绘制曲线。换用 `gates_1033` 可查看未通过整段检查而保留原轨迹的输入，`forest_1001` 则展示上游未返回轨迹的情况。任务编号可在 [attempts.csv](test/attempts.csv) 中查找。图中是位置投影，中心净距按完整三维坐标计算。

[生成器](../scripts/generate_cases.py)按开阔通道、单柱绕行、错位双门、垂向绕障、随机柱林五种模板构造输入。每类调参编号 101 至 120，正式编号 1001 至 1100。编号与类别共同决定随机种子。开阔通道的远墙固定，任务初状态和目标可变。正式集每种模板取 100 个输入。

1. 在 0.1 m 栅格输入上，每项任务调用 7 次原版 `reboundReplan`。同次返回结果由所有对照方法共用，消融只在首轮执行。调参集中 0.01 对应的逐对平均积分降幅最高，正式集使用固定系数 0.01。
2. `scenes.json` 保存每个任务的起终点、初速和障碍盒。`measurements.csv.gz` 用 `id,rep,mode` 唯一标识记录。首轮 `rep=0` 保存三维控制点，按每组三个坐标还原，每行一个点。后续轮只保留标量。`planner.txt.gz` 保存去除终端转义符的规划输出。
3. `attempts.csv` 每项输入一行。`planned` 表示上游返回，`valid` 还要求起点和终点位置误差均小于 0.20 m 且整段通过膨胀图检查。`accepted` 表示实际采用修改。`plan_us`、`extra_us` 分别是原函数和新增模块的耗时中位数，`total_us` 来自每次相加再取中位数。
4. `metrics.csv` 一行对应一条有控制点的输出。`h` 为结点间隔，`band` 为在膨胀占据图上通过的最大离散余量档位，负值表示未通过零余量检查。`min_distance` 按未膨胀的实体盒测量中心欧氏距离。`clearance_audit.csv` 另用分段多项式驻点和边界数值求根复核距离。三者有不同的几何含义。
5. `summary.csv` 的 `overall` 行统计 `guard`。`valid` 为基线合格分母，`kept_valid` 为处理后的合格数。先求每一对的相对降幅再取平均得到 19.65%。先求均值再作比值则为 17.09%。自助抽样使用任务对、种子 20261220 和 10 000 次抽样。

| `mode` | 解释 |
| --- | --- |
| `base` | 未修改的上游原解 |
| `raw` | 固定首尾控制点后直接平滑，未作可行性筛选，只离线比较 |
| `post` | 无约束方向加事后筛选与余量分档 |
| `zero` | 加入导数约束，只要求通过零余量检查 |
| `band` | 加入导数约束，并保持原始余量档位 |
| `guard` | 完整改进，另锁定近障区间并复查变化段 |
| `sweep_*` | 调参集中改变正则权重，其他条件与 `guard` 相同 |

### 三种典型场景的闭环飞行

闭环组使用[同一组地图](../config/flights.json)和[共享规划参数](../config/planner.yaml)。补充试验仅在改进组覆盖 `ugp/protected_padding`，水平膨胀试验给两组同时覆盖 `grid_map/obstacles_inflation`。各批由 [series.py](../scripts/series.py) 按场景索引与重复序号之和的奇偶性交替执行。每对由两次独立 ROS 运行组成。对齐起终点与目标发布时间，后续感知和状态反馈由各自仿真产生。正式计量关闭 RViz，录屏演示不进入统计。

- `场景_序号_算法/mission.json` 记录输入、样条、起始时刻、轨迹编号和事件。`start_ns` 为该次目标发布时间，`t` 和 `elapsed` 均为相对秒数。命令发布前需至少四帧非空点云，最近 50 条里程计的最大起点误差低于 5 mm，最大速率低于 0.01 m/s。
- `odom.csv.gz` 保存时间、位置、速度、姿态四元数及机体系角速度。`cmd.csv.gz` 保存位置指令、速度、加速度、偏航角、偏航角速度和样条编号。`planner.txt.gz` 只保留与规划有关的控制台输出。原始主机名和全量 ROS 系统日志不上传。
- `flights.csv` 每次飞行一行。`arrived` 表示位置误差小于 0.20 m、速率小于 0.15 m/s 且连续保持至少 0.50 s，任务超时 22 s。`intersects` 仅检查中心采样点是否进入实体盒。`below_033` 标出最小中心净距小于 0.33 m 的任务。
- `reference_jerk` 积分到每条样条被替换、结束或数据截止三者中最早的时刻。`command_window_jerk` 改用指令实际携带的编号。跨样条跳变量另存。`summary.csv` 按算法取组均值，`pairs.csv` 按同地图同序号配对，变化量的方向为改进版减原版，`change_pct` 为正表示积分下降。
- `attitude.csv` 与 `attitude_summary.csv` 是姿态复核。[程序](../analysis/attitude.py)从机体系角速度的前两分量计算推力方向变化率。另以实际四元数旋转 0.26 m 机臂，检查半径 0.062 m 的理想桨盘与实体盒是否相交。`envelope_gap` 为桨毂到盒的距离减去桨半径。对非正余量，另检查盒在桨盘平面上的截面。`disk_samples` 按时间去重。每个记录时刻检查四个桨盘。

主试验原版 [rise_06_base](flights/rise_06_base/mission.json) 的 23 个桨盘相交样点保留在主结果内。改进版 [passage_03_guard](flights/passage_03_guard/mission.json) 的最小包围球余量为 4.65 mm。补充试验 [rise_03_guard](reserve/rise_03_guard/mission.json) 的 14 次局部修改均被接受，全程参考轨迹积分仍比同对原版升高 18.14%。论文图 5-12 和图 5-13 分别展示绕行过程与桨盘复核。

独立复跑保持主试验参数，18 对的分段积分全部下降，逐对平均降幅为 25.58%。最小中心净距均值减少 8.86 cm，推力方向变化率均方根在 17 对中下降，峰值仅在 7 对中下降。改进版 [rise_02_guard](replication/rise_02_guard/mission.json) 在 6.809 s 至 6.844 s 间检出 8 个与第二道低墙相交的桨盘样点，最小包围球余量为 −7.04 mm。

水平膨胀试验按机臂长度加桨半径设置 `map_inflation_m=0.322`。水平每侧由 2 格增加至 4 格，垂向仍为 1 格，改进版保护余量为 0.23 m。36 次飞行全部抵达，18 对参考轨迹分段积分均下降。逐对平均降幅为 30.12%，改进版最小中心净距均值增加 0.48 cm。推力方向变化率均方根在 14 对中下降，峰值在 13 对中下降。原版与改进版分别测得最小桨盘包围球余量 5.42 cm 和 20.36 cm，未检出相交样点。该组与主试验分别汇总。

![四批试验分别统计的降幅和包围球余量](figures/batches.png)

### 上游点云与引导方法

[三维点云](complex/maps)来自原工程的 `mockamap` 和 `random_forest` 节点，尺寸均为 40 m × 40 m × 3 m。前者使用种子 127、181、211、305。后者使用 200、260、320、360 个随机柱体的生成参数，圆环数量参数均为 200。生成器的实际输出由 [dense_maps.py](../scripts/dense_maps.py) 采集。`npz` 中的 `xyz` 保存原始顺序的三维单精度坐标。`json` 给出算法启动前确定的起终点、地图参数、点数、点云摘要与直线占据段数。噪声 127 和独立原始试飞的点云坐标逐字节相同。重放时飞行器接收局部感知节点输出的点云。

- [开发记录](engineering/guide-development.csv)列出 5 次调整在 4 张开发地图上的 20 次飞行。V1 进行短程选点和端点校正，V2 加入拟合与时间调整，V3 收紧导数约束，V4 引入转弯拟合，V5 调整方向和近障代价。开发试飞单独保存，正式对照重新运行两种方法。
- [点云初试](complex_pilot)只比较原版与等时平滑，4 对，时限 44 s。后续各组时限 58 s，保持 `0.322 m` 水平膨胀，局部引导版的附加近障保护为 `0.03 m`。[六图对照](complex_guide)运行 V3，[八图对照](complex)运行 V5。八图中的噪声 305 与柱环 360 在 V5 参数确定后加入。[反向飞行](reverse)把八张地图的起点和终点交换，每张补充一对。在每一批内按[试验协议](../config/protocol.json)规定的地图及轮次顺序执行。
- [交换起终点](reverse)沿相反方向飞行。柱环 360 的原终点位于地图右边，机头初始朝向地图外侧，第一次启动收到 405 帧空点云，未发布目标。统一把 8 张地图及反向起终点绕竖直轴转 180°，让仿真器初始朝向与任务方向一致。记录时通过[坐标转换](../scripts/reverse_frame.py)将里程计位置、姿态、指令及控制点还原到原地图。机体系角速度不变，调试日志仍用仿真器坐标。用 `python3 analysis/frame_tests.py` 检查转换。
- [短程引导案例](figures/guide_timeout.png)取 `complex_guide/perlin127_03`。原版末次发布后记录到 188 条 `Ran out of pool` 日志，起终点处理失败，距目标还差 4.28 m。相应的 [A* 索引检查](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/path_searching/include/path_searching/dyn_a_star.h#L102-L113) 和[端点调整](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/path_searching/src/dyn_a_star.cpp#L91-L135)均来自上游代码。改进版经另一条通道抵达。可在[回放工具](../tools/review/README.md)中逐帧定位。

| 文件 | 复算方式 |
| --- | --- |
| `flights.csv` | 用里程计中心和旋转后的桨盘检查点云中边长 0.1 m 的体素。`clean_arrived` 要求抵达且中心与桨盘均无相交样点。`envelope_gap` 取四个桨毂到体素的最小距离减桨半径。负值触发桨盘平面截面复查 |
| `summary.csv` | 按地图与方法汇总抵达数、检查结果和紧停警告，连续性能指标按该组已抵达记录计算 |
| `pairs.csv` | 每组同一地图、同一重复号形成一对。`both_arrived` 对应双方均抵达，`both_clean` 进一步要求双方均通过几何复核。`delta_*` 为改进减原版，`change_pct` 为逐对积分降幅均值 |
| `guidance.csv` | `ego`、`bend`、`restart`、`finish` 分别表示原版反弹、转弯拟合、静止重新起步和终点短接。`attempts` 含发布和暂缓更新，耗时单位为 μs。`all_before/after` 以完整发布样条统计最后的等时平滑 |
| `paired_detail.csv` | 按双方抵达的任务逐对保存用时、分段积分、跟踪误差、净距和推力方向变化率的差异。`active_ratio` 为两组有效参考时长之比（改进 / 原版）。`same_time_pct` 按论文式（6-10）统一时长后再换算 |
| `motion.csv` | 按里程计样点累计低于 1 m/s 和 0.2 m/s 的时间，统计末次发布后索引越界条数及最后 5 s 机体位置距最终位置的最大距离 |
| `robustness.csv` | 首行包含全部配对，其余各行依次去掉一张地图。`equal_map_pct` 先取图内均值再对地图等权平均，`command_pct` 按位置指令实际携带的样条编号确定生效区间 |

以下命令将八图对照重新计算到临时目录。替换第一行的批次名称，可复算短程引导、反向飞行、终点短路径与变步长试验。点云初试仅使用 `complex_metrics.py`。

```bash
batch=results/complex
out=$(mktemp -d)
python3 analysis/complex_metrics.py "$batch" --maps results/complex/maps --out "$out"
python3 analysis/guidance.py "$batch" --out "$out"
python3 analysis/robustness.py "$batch" --tables "$out"
```

[中文飞行汇总表](flights_zh.csv)按组列出抵达数、几何复核、用时和跟踪误差。其连续指标统一按双方都抵达的配对计算。每批首行是全组统计，下面按场景展开。运行 `python3 analysis/overview.py --out "$out/summary.csv"` 可从逐次数据重建。

### 终点绕行与复验

[噪声 305 的第 3 对](figures/near_goal.png)在飞行中段和接近终点时出现两次明显分歧。原版在 16.536 至 16.641 s 记录到 22 个桨盘相交样点，转弯引导版沿较低路线通过。转弯引导版在接近目标至 1.43 m 后又绕至 5.74 m 处。由这两段记录分别检查途中间隙和终点选路。

- [离线试算](terminal/probe.csv)取八图对照中噪声 305 和 181 的全部改进飞行，提取初始位置距目标 0.5 至 3.8 m 的 39 条样条。保持当时的参考位置、速度、加速度，尝试直接拟合至终点。使用原始地图的全部体素筛查，每个候选保存试算状态，通过者另存[完整控制点](terminal/probe.json)。采样间隔上限 0.5 ms，采样最小距离减去速度上界乘半个最大采样间隔，得到全段净距下界。
- [在线复验](terminal/approach.csv)以两轮独立飞行的里程计记录为准。`time_38`、`path_38` 和 `max_38` 依次表示首次进入目标 3.8 m 范围后直到记录结束的用时、航程与最大剩余距离。后缀 `20` 对应 2 m。`uses` 表示短路径的实际发布次数。在线节点只接收局部点云，终点检查通过后按现有时序继续更新感知。
- 用 `python3 analysis/terminal.py --out "$out"` 可在临时目录重算上述两张表。构建后追加 `--probe "$UGP_WS/devel/lib/ego_planner/terminal_probe"`，即可从飞行记录重新求解短路径。完整批次由 `bash scripts/reproduce.sh terminal` 启动，使用 `--guided --bend --terminal --pad .03 --inflation .322`。

### 折返与搜索步长

[噪声 127 的反向飞行](figures/resolution.png)中，距目标 6.81 m 的第 37 个参考状态出现了大幅折返。用相同的三维起点、速度方向、终点、障碍膨胀和完整地图重新搜索，按 0.2 m 步长得到 22.23 m 的引导折线，按 0.1 m 步长得到 10.37 m 的引导折线。

- [离线记录](engineering/resolution.csv)覆盖这次飞行中距目标 12 m 以内的 46 个参考状态。[路径坐标](engineering/resolution.json)按原地图坐标系保存。`tested` 表示粗搜索的折线长度达到直线距离的 1.45 倍且多出至少 1 m。`changed` 表示满足该条件、细搜索成功且新折线不超过原长的 90%。`backtrack_x` 项按最大横坐标减起始横坐标计算。
- [在线记录](engineering/decisions.csv)包含变步长与跟踪包络各批次的正反向试验。用已经观测到的点云判断是否需要细搜索。每次触发记录两段折线的长度和是否采用细搜索的结果。`issued` 为随后下发的样条编号，暂缓发布时为 0。`us` 为该次规划的总耗时，单位为微秒。终点短路径与变步长两种方法分别在转弯引导版上启用。
- 用 `python3 analysis/resolution.py --out "$out"` 复算表格。构建后加上 `--probe "$UGP_WS/devel/lib/ego_planner/route_probe"` 可重新搜索全部折线。`bash scripts/reproduce.sh adaptive-reverse` 和 `bash scripts/reproduce.sh adaptive` 分别启动两个方向的对照飞行。

### 重试期间的姿态检查

[重试表](engineering/retries.csv)以原样条编号为单位，汇总各引导试验中发现轨迹前方有新占据格、且本次规划暂缓发布的记录。首条相关日志的时刻为 `first_s`，新样条的发布时间为 `issued_s`，控制指令首次使用新编号的时刻为 `next_cmd_s`。`delay_s` 计算从首次记录到新编号生效的时间，期间若出现多次重试，合并在同一行。若至试验结束仍无新轨迹，则 `new_id` 为 0，计时至任务结束。

`old_reference_gap_m` 在完整点云中按不超过 1 ms 的间隔检查原样条随后最多 1.15 s 的参考中心净距。`center_m`、`envelope_m` 和 `hit_samples` 使用该次重试期间的实际里程计位置和姿态，包括时段两端的相邻样点。最后两列另向后延长 0.50 s，用于观察接管后的跟踪。运行 `python3 analysis/retries.py --out "$out"` 即可复算。

### 跟踪误差与机体包络

- [相交样点](engineering/contact.csv)取噪声 127 变步长反向第 3 对中包围球余量最小的时刻。第 50 条参考样条的坐标、里程计位置、旋转后的桨毂位置和障碍体素坐标使用同一地图系。`disk_gap` 为桨盘平面内桨毂到障碍截面的最短距离减桨半径。
- [连续发布的样条](engineering/lookahead.csv)将上述体素固定，按不超过 1 ms 的采样间隔检查该次飞行的全部参考样条，并计入切换点。`full_distance` 和 `executed_distance` 分别针对完整和生效部分。`enters` 表示膨胀前的参考位置加上新圆柱包络是否会触及该体素。`first_offset` 为首次触及相对于该条发布时间的秒数，`advance_s` 为这条样条比首个桨盘相交样点提前发布的时间。
- [包络尺寸依据](engineering/offsets.csv)逐图统计八图转弯引导版的 79 119 条控制指令。每次都将里程计位置和倾角正弦值插值到指令时刻。`lateral` 是水平跟踪误差的模，`vertical` 是高度误差绝对值。`bound_z` 加上机臂与桨叶长之和乘倾角正弦值。水平误差第 99 百分位数为 11.80 cm，垂向合计的样本最大值为 17.13 cm。按厘米向上取整，得到半径 44.2 cm、半高 18 cm 的圆柱。
- [连通分量](engineering/envelope_maps.csv)来自完整点云下的离线检查。先在仿真坐标系中做与感知节点相同的体素滤波，再把每个网格与观测立方体的水平和垂向间距同包络尺寸比较。对三维栅格做六邻域连通标记。`connected` 记录起终点是否在同一自由连通分量内，`bytes_sha256` 对应按行优先存放的单字节占据掩码。在线规划只读取局部观测。
- 用 `python3 analysis/envelope.py --out "$out"` 复算位置、姿态和相交数据。构建后加上 `--probe "$UGP_WS/devel/lib/ego_planner/route_probe"` 可复算全部 16 个方向的连通分量。运行 `bash scripts/reproduce.sh envelope-reverse` 或 `bash scripts/reproduce.sh envelope` 可重新飞行。

### 垂向分层与近障制动

- [整图选路](engineering/layer_search.csv)从反向起点静止状态出发，两种方式均取 0.2 m 步长。为对比完整点云，离线把队列弹出上限设为 90 万次。噪声 127 的折线由 56.08 m 缩短到 39.51 m。在线保留 45 000 次上限，点云仍由局部感知节点发布。
- 分层后搜索网格的中心间距仍为 0.1 m。每一列以 5 mm 厚的薄层记录被占据的高度。对样条细分段的包围盒，检查它覆盖的全部薄层。两种方法共用水平半径 0.442 m、垂向半高 0.18 m 的包络。
- [制动延迟试算](engineering/braking.csv)取整格包络反向组噪声 305 第 2 次的第 3 条样条。用首次告警及随后每隔 10 ms 的参考状态试算。`feasible` 标记是否找到同时满足导数界和几何检查的制动样条。立即接管时，参考运动经 0.90 s 停止，采样误差修正后的全段中心净距下界为 51.01 cm。
- [在线制动记录](engineering/brake_events.csv)按实际发布编号与时间整理。`duration` 和 `active` 分别是制动样条总时长和实际生效时长。`min_gap` 是生效期间按里程计姿态计算的最小桨毂包围球余量，单位为米。后续样条可能在完全静止前已接续。
- `python3 analysis/intervention.py --out "$out"` 从[折线和制动控制点](engineering/intervention.json)复核端点、导数与完整点云净距。编译后加上 `--probe "$UGP_WS/devel/lib/ego_planner/route_probe"` 可重新生成搜索结果并逐边检查占据网格。

### 相邻采样之间的几何复核

[帧间检查](../analysis/swept.py)和三维回放采用相同的位置线性插值、姿态短弧球面线性插值。设相邻样点之间的平移长度为 `d`，姿态转角为 `θ`。距机体中心不超过 `l` 的点，从较近的时间端点运动到区间内任一时刻，位移不超过 `(d + l θ) / 2`。机体中心取 `l = 0`，桨毂取 `0.26 m`，桨盘任一点取 `0.322 m`。[包围球和桨盘示例](figures/swept.png)展示了需要按实际姿态区分的情形。

[逐次结果](engineering/swept.csv)中的 `sample_hit` 表示里程计采样点已经检出相交。对其余飞行，先将全程最小桨毂包围球余量减去所有区间内桨毂位移上界的最大值。该下界 `sphere_lower_m` 与中心净距下界 `center_lower_m` 均为正的飞行标为 `bounded`。余下的飞行对每个候选区间取中点姿态，按桨盘上任一点的位移界扩大障碍盒，按需递归二分。全程通过的记为 `refined`，有相交见证的记为 `between_hit`，二分到上限仍未判定的记为 `unresolved`。`candidates` 统计初筛后的区间、桨盘和障碍组合数，`depth` 为最大二分层数。

在项目根目录执行 `python3 analysis/swept.py --out "$out"`，可从里程计、点云和各次飞行的采样复核表中重建这份结果。

### 运行与故障记录

- 最初的纯上游试飞与主试验完成后，点云进程在清理阶段报告 `boost::lock_error`。主试验 36 份记录全部先抵达并写入，再收到 SIGINT。主试验中退出信号比末条里程计时间戳晚 0.736 至 0.833 s。其余进程均返回 0。详见[逐次退出记录](engineering/flights-exits.csv)。
- 独立测试给两个点云节点发送相同的里程计和五个点，其中三个在视野内。上游全局定时器和局部定时器各运行三次，各收到 18 帧正确输出。前者退出值均为 −6，后者均为 0，见[定时器隔离试验](engineering/timer-test.json)。常规构建仅在两组共用的感知程序副本中改变定时器生存期，回调及周期不变。补充试验、[独立复跑](engineering/replication-exits.csv)和[水平膨胀试验](engineering/footprint-exits.csv)中均未再发生，另见[补充试验退出记录](engineering/reserve-exits.csv)。
- 主试验 `rise_04_base` 有一次主节点端口冲突，系统报错 `OSError [Errno 98] Address already in use`，发生在发送目标之前。修正 [master](../scripts/runtime.py) 的端口选择后从未开始的任务继续，已记录飞行未替换。正式失败和技术启动故障分开处理。
- 独立构建通过 763 项 C++ 数值与碰撞检查、252 项转弯拟合检查、20 项终点短路径检查、48 006 项机体包络检查、116 004 项垂向分层检查和 3 004 项制动检查。重跑正式集全部 500 项各一次，首轮除两列耗时外共 2 755 行一致，其中 2 706 行含完整控制点。每次闭环运行重新接收 ROS 消息，后续重规划随反馈而变。
- [构建记录](engineering/build.json)中，原工作区接入扩展前后的原版可执行文件 SHA-256 相同。不同工作区的二进制包含各自的源文件和库路径，文件摘要不同。独立构建的局部试验 `metrics.csv` 和 `summary.csv` 与首批结果逐字节相同。

`scripts/verify.py` 对四批改进版的 604 条决策日志逐次复核。每条记录都要求与同一顺序的下发样条匹配，按控制点三阶差分和结点间隔独立复算整段积分，再与输出日志比较。事件中的 `before` 和 `after` 均针对当次生成的完整曲线，闭环主指标仅累加其生效部分。

如需从新的原始记录导出同样的诊断，在录制主机上运行 `python3 scripts/exit_status.py 飞行组目录 输出.csv`。原始日志只在本机工作目录内保留。
