# 中文绘图、仿真录屏与对比视频

[完整讲解视频](../../deliverables/EGO-Planner仿真对比.mp4) · [三维交互回放](../review/README.md) · [数据字典](../../results/README.md)

视频共 19 个章节，时长 4 分 38.40 秒。画面为 1920 × 1080、30 帧/秒、H.264、YUV 4:2:0，共 8 352 帧。中文讲解采用 48 kHz 单声道 AAC，另有一条包含 66 段中文讲解的可选字幕轨。支持章节标记的播放器可直接跳转。下表按章节起点取近似秒数。

| 起点 | 画面内容 | 记录来源 |
| --- | --- | --- |
| 00:00 | 课题与图例 | 八图对照的柱环 360 |
| 00:07 | 立柱和圆环之间的全景与跟随视角 | `complex/forest360_01`，第 1 对 |
| 00:28 | 上游三维噪声地图 | `complex/perlin127_01`，第 1 对 |
| 00:48 | 通道受阻与重新选路 | `complex_guide/perlin127_03`，回放第 11 至 41 秒 |
| 01:05 | 参数确定后新生成的地图 | `complex/perlin305_01`，第 1 对 |
| 01:26 | 终点附近绕行的局部放大 | `complex/perlin305_03_guard` 仿真飞行记录与 `terminal/probe.json` 离线拟合 |
| 01:42 | 终点短路径复验 | `terminal/perlin305_01`，从第 16 s 播放，第 26.5 s 起加速至 8 倍 |
| 02:00 | 新障碍出现后的制动与转向 | `layers_reverse/perlin305_01_guard`，前 4 s 以 0.2 倍速播放 |
| 02:22 | 柱环 320 的上下对照原生录屏 | `captures/forest_movie_*`，画面取自 RViz 中部 |
| 02:40 | 交错立柱的并排原生录屏 | `captures/slalom_*`，保留 RViz 窗口 |
| 02:53 | 交错立柱的位置与速率 | `flights/slalom_01` |
| 03:06 | 双门通道 | `flights/passage_01` |
| 03:18 | 低墙越障与侧视高度 | `flights/rise_01` |
| 03:31 | 端点锁定、近障保护和控制点位移 | 单柱绕行任务 1054 |
| 03:42 | 单柱绕行的加加速度曲线 | `profiles` 中的单柱任务 |
| 03:53 | 垂向绕障的侧视图 | 垂向绕障任务 1098 |
| 04:03 | 后备路径和样条 | 柱林任务 1031 及两组各 500 项统计 |
| 04:15 | 等时平滑结果 | 正式局部集、典型场景和水平膨胀复验 |
| 04:27 | 八图闭环结果 | `complex` 的 32 对飞行 |

在项目根目录运行 `python3 tools/video/check_film.py --decode` 可解码全片，核对画幅、帧率、章节时间、讲解留白和字幕文本。

## 画面如何生成

- [回放清单](../../results/replay.json)由[汇总脚本](../../analysis/replay.py)生成。飞行片段用目标发布时间对齐，姿态由相邻四元数同向化后插值，轨迹线根据里程计生成。较早抵达的一组保持最后一帧。速率曲线和样条发布时间共用同一时间轴。
- [复杂点云画面](dense.py)以原始三维坐标生成光照和深度投影。右侧两个近景跟随对应的飞行器。虚线按当时生效的样条控制点和结点求值。全景中放大机体便于观察。第 6 个片段的[终点特写](approach.py)以青绿色标出里程计路线，紫色为从同一参考状态求得的候选样条。图中的横轴从第 43 次发布开始。第 7 个片段来自另一轮闭环试验，轨迹和下方发布时间均取自该轮的实际记录。
- [近障制动](braking.py)用实测姿态和机臂长度画出机体，右侧实测速率与指令速率分别取自里程计及控制指令。俯视画面每隔 0.1 m 提取当前高度附近上下各 0.25 m 的点，按机体高度在相邻切片之间插值。紫色区间从第 5 条制动轨迹发布到第 6 条样条接续。
- [RViz 录屏](chapter.py)来自独立运行的两对飞行，按录屏开始时刻对齐，单独存放[来源信息及运动记录](../../results/captures)。论文中柱环 320 的截图使用另一次单独采集的 `forest_stills`。执行 `python3 tools/video/recordings.py --check` 可核对图像摘要、指令、抵达状态及视频规格。
- 两个局部试验均选择该类任务中积分降幅最接近中位数的一例。按至多 5 ms 的间隔生成曲线样本。三次样条的加加速度按结点区间画成阶梯，平方积分由控制点差分直接计算。后备规划片段的虚线表示三维引导折线。
- 讲解文本见 [narration.json](narration.json)。[配音脚本](narrate.ps1)调用本机简体中文语音引擎，[混音脚本](sound.py)按章节时长对齐、检查留白。字幕按语音停顿分句，连同章节名称一起写入成片。用播放器的字幕菜单选择“中文讲解字幕”。

## 从归档复算

在根目录启动 [Ubuntu 运行环境](../../README.md)，以下命令把图片与预览放在新建目录中。

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
work=$(mktemp -d)
mkdir -p "$work/figures"
python3 analysis/figures.py --out "$work/figures"
python3 analysis/diagrams.py --out "$work/figures"
python3 recovery/illustrate.py "$work/figures/recovery_examples.png"
python3 analysis/complex_figures.py --out "$work/figures"
python3 tools/video/render.py results/replay.json --preview-dir "$work/preview"
```

若要重建清单和五个局部采样文件，在项目根目录运行 `python3 analysis/replay.py`。成片保留两组连续录屏，仓库中只存一份成片。单用归档即可重绘所有分析片段，两个 RViz 章节自动使用原始定时截图，每个规划器各四张。

```bash
python3 tools/video/render.py results/replay.json -o "$work/replay.mp4"
```

## 重新录制并合成讲解

已构建工程时，可使用隔离的 Xvfb 屏幕再录一遍。以下命令在仓库根目录的 WSL 终端中运行。新的飞行轨迹及用时会随传感消息的接收时刻略有变化。

```bash
work=$(mktemp -d)
bash scripts/capture.sh slalom base  "$work/slalom-base" --movie
bash scripts/capture.sh slalom guard "$work/slalom-guard" --movie
bash scripts/capture.sh forest320 base "$work/forest-base" \
  --inflation .322 --timeout 58 --movie
bash scripts/capture.sh forest320 guard "$work/forest-guard" \
  --inflation .322 --timeout 58 --movie --guided --bend --pad .03
```

在有简体中文桌面语音的 Windows 上，于项目根目录的 PowerShell 中运行以下命令。将第二行打印的目录提供给 WSL。

```powershell
.\tools\video\narrate.ps1 -Output "$env:TEMP\ugp-narration" -Rate 1
Write-Output "$env:TEMP\ugp-narration"
```

回到上面的 WSL 终端，执行第一行后粘贴 Windows 目录并回车。纯画面版可省略与 `voice` 相关的参数和步骤。

```bash
read -r voice
python3 tools/video/render.py results/replay.json \
  --cloud-movies "$work/forest-base/rviz.mp4" "$work/forest-guard/rviz.mp4" \
  --rviz-movies "$work/slalom-base/rviz.mp4" "$work/slalom-guard/rviz.mp4" \
  --voices "$(wslpath -u "$voice")" -o "$work/comparison.mp4"
ffmpeg -v error -xerror -nostdin -i "$work/comparison.mp4" -f null -
```

程序在输出文件同级的临时目录中编码，检查流格式、画幅、帧数及大小后替换目标。默认体积上限为 74 MiB，可通过 `--max-mib` 调整。
