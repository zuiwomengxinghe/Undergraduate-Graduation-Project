#!/usr/bin/env python3
"""Render a Chinese comparison film from a replay manifest and actual CSV logs."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile

import cv2

from chapter import Capture, ForestCapture, Intro, Method, PairedCapture, Replay, Results
from drawing import H, W
from trajectory import Scene
from dense import DenseFlight
from recovery_case import RecoveryCase
from approach import Approach
from braking import Braking
from sound import optional_subtitles, prepare


FPS = 30
BLEND = 10


def chapters(manifest, rviz_movies=None, cloud_movies=None):
    root = manifest.resolve().parent
    doc = json.loads(manifest.read_text(encoding="utf-8-sig"))
    doc.setdefault("title", "基于 EGO-Planner 的无人机轨迹规划仿真与改进")
    scenes = [Scene.read(root, item) for item in doc["scenes"]]
    if not scenes:
        raise ValueError("需要提供至少一个回放场景")
    clouds = [DenseFlight(root, d) for d in doc.get("clouds", [])]
    items = [Intro(doc, scenes[0], clouds[0] if clouds else None)] + clouds[:2]
    if doc.get("diagnostic"):
        items.append(DenseFlight(root, doc["diagnostic"]))
    items += clouds[2:]
    if doc.get("approach"):
        items.append(Approach(root,doc["approach"]))
    if doc.get("finish"):
        items.append(DenseFlight(root,doc["finish"]))
    if doc.get("braking"):
        items.append(Braking(root,doc["braking"]))
    if cloud_movies:
        doc["rviz_forest"] = [x.resolve() for x in cloud_movies]
    if doc.get("rviz_forest"):
        items.append(ForestCapture(root, doc))
    if rviz_movies:
        doc["rviz_pair"] = [x.resolve() for x in rviz_movies]
    if doc.get("rviz_pair"):
        items.append(PairedCapture(root, doc))
    elif doc.get("rviz"):
        items.append(Capture(root, doc))
    for n, scene in enumerate(scenes, 1):
        if scene.local and doc.get("controls"):
            items.append(Method(scene, doc.pop("controls")))
        items.append(Replay(scene, n, doc["method"]))
    if doc.get("recovery"):
        items.append(RecoveryCase(root, doc["recovery"]))
    items.append(Results(doc["summary"], doc["method"]))
    if doc.get("cloud_summary"):
        items.append(Results(doc["cloud_summary"], doc["cloud_summary"]["method"]))
    return items, doc["title"]


def previews(items, dest):
    dest.mkdir(exist_ok=True, parents=True)
    for i, chapter in enumerate(items, 1):
        times = [chapter.seconds*.52]
        if isinstance(chapter, (DenseFlight, RecoveryCase, Approach, Braking)):
            times = [.15,chapter.seconds*.52,chapter.seconds-.2]
        if isinstance(chapter, Replay):
            times = [0, chapter.lead + .52*chapter.scene.duration/chapter.scene.speed,
                     chapter.seconds-.2]
        for j, t in enumerate(times, 1):
            name = dest / f"{i:02d}-{type(chapter).__name__}-{j}.png"
            if not cv2.imwrite(str(name), chapter.at(t)):
                raise RuntimeError(f"保存失败 {name}")
            print(name)


def frames(items):
    prev = None
    for chapter in items:
        first = chapter.at(0)
        if prev is not None:
            for k in range(1, BLEND+1):
                u = k/(BLEND+1)
                u = u*u*(3-2*u)
                yield cv2.addWeighted(prev, 1-u, first, u, 0)
        yield first
        prev = first
        for k in range(1, math.ceil(chapter.seconds*FPS)):
            prev = chapter.at(k/FPS)
            yield prev


def inspect(path, count):
    result = subprocess.check_output([
        "ffprobe", "-v", "error", "-show_streams", "-select_streams", "v:0",
        "-of", "json", str(path)])
    stream = json.loads(result)["streams"][0]
    if (stream["codec_name"] != "h264" or stream["pix_fmt"] != "yuv420p" or
            (stream["width"], stream["height"]) != (W, H) or
            int(stream["nb_frames"]) != count):
        raise RuntimeError("输出文件格式或帧数不符合预期")


def encode(items, title, output, max_mib, voices=None):
    output = output.resolve()
    if output.suffix.lower() != ".mp4":
        raise ValueError("请指定 MP4 输出路径")
    output.parent.mkdir(parents=True, exist_ok=True)
    count = sum(math.ceil(c.seconds*FPS) for c in items) + BLEND*(len(items)-1)
    seconds = count/FPS
    limit = int(max_mib * 1024**2)
    rate = min(15000, int(.92*limit*8/(seconds+2)/1000))
    if rate < 300:
        raise ValueError("码率过低，请缩短回放或提高 --max-mib")
    with tempfile.TemporaryDirectory(prefix="replay-", dir=str(output.parent)) as folder:
        target = Path(folder) / "video.mp4"
        inputs, tracks = prepare(items, FPS, BLEND, Path(folder), voices)
        command = [
            "ffmpeg", "-nostdin", "-v", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
            "-s:v", f"{W}x{H}", "-r", str(FPS), "-i", "pipe:0", *inputs, *tracks,
            "-vf", "scale=in_range=full:out_range=tv:out_color_matrix=bt709",
            "-c:v", "libx264", "-preset", "medium", "-threads", "6", "-crf", "17",
            "-maxrate", f"{rate}k", "-bufsize", f"{2*rate}k", "-pix_fmt", "yuv420p",
            "-colorspace", "bt709", "-color_trc", "bt709", "-color_primaries", "bt709",
            "-movflags", "+faststart", "-metadata", f"title={title}", str(target),
        ]
        print(f"{W}×{H}  {FPS} fps  {seconds:.2f} s  {count} 帧", flush=True)
        with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
            try:
                for i, frame in enumerate(frames(items), 1):
                    proc.stdin.write(memoryview(frame))
                    if i % 300 == 0:
                        print(f"已写入 {i}/{count} 帧", flush=True)
            finally:
                proc.stdin.close()
            if proc.wait() != 0:
                raise RuntimeError("FFmpeg 编码失败")
        if voices:
            optional_subtitles(target)
        inspect(target, count)
        if target.stat().st_size > limit:
            raise RuntimeError("视频超出体积上限")
        os.replace(target, output)
    print(f"{output}  {output.stat().st_size/1024**2:.2f} MiB")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, help="UTF-8 编码的 JSON 回放清单")
    parser.add_argument("-o", "--output", type=Path, help="写入或更新指定 MP4")
    parser.add_argument("--preview-dir", type=Path, help="保存关键帧，单独使用时不生成视频")
    parser.add_argument("--rviz-movies", type=Path, nargs=2, metavar=("BASE", "GUARD"),
                        help="用两段单独录制的交错立柱 RViz 视频替代清单中的截图")
    parser.add_argument("--cloud-movies", type=Path, nargs=2, metavar=("BASE", "GUARD"),
                        help="以两段柱环 320 的 RViz 实录替换定时截图")
    parser.add_argument("--voices", type=Path, help="narrate.ps1 输出的中文 WAV 目录")
    parser.add_argument("--max-mib", type=float, default=74, help="文件大小上限，默认 74 MiB")
    args = parser.parse_args()
    if not args.output and not args.preview_dir:
        parser.error("至少指定 -o 或 --preview-dir 其中一项")
    cv2.setNumThreads(2)
    items, title = chapters(args.manifest, args.rviz_movies, args.cloud_movies)
    try:
        if args.preview_dir:
            previews(items, args.preview_dir)
        if args.output:
            encode(items, title, args.output, args.max_mib, args.voices)
    finally:
        for chapter in items:
            if isinstance(chapter, (Capture, PairedCapture)):
                chapter.close()


if __name__ == "__main__":
    main()
