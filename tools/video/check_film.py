#!/usr/bin/env python3
"""Check the delivered film, chapter boundaries, optional subtitles and spoken time windows."""
import argparse
import json
from pathlib import Path
import re
from subprocess import check_output, run

import numpy as np

ROOT=Path(__file__).resolve().parents[2]


def clock(stamp):
    h,m,s,f=map(int,re.split("[:,]",stamp))
    return h*3600+m*60+s+f*.001


def normalize(text):
    return re.sub(r"[，。！？\s]|<[^>]+>","",text)


def check(path,decode=False):
    probe=json.loads(check_output(["ffprobe","-v","error","-show_streams","-show_chapters",
                                   "-of","json",path]))
    streams={s["codec_type"]:s for s in probe["streams"]}
    video,audio,sub=(streams[k] for k in ("video","audio","subtitle"))
    assert video["codec_name"]=="h264" and video["pix_fmt"]=="yuv420p"
    assert video["avg_frame_rate"]=="30/1" and (video["width"],video["height"])==(1920,1080)
    assert audio["codec_name"]=="aac" and audio["channels"]==1 and int(audio["sample_rate"])==48000
    assert sub["codec_name"]=="mov_text" and not sub["disposition"]["default"]
    assert audio["tags"]["language"]==sub["tags"]["language"]=="zho"
    total=int(video["nb_frames"])/30.
    assert abs(float(audio["duration"])-total)<.03
    chapters=probe["chapters"]
    text=json.loads(Path(__file__).with_name("narration.json").read_text(encoding="utf-8"))
    assert [c["tags"]["title"] for c in chapters]==[x["name"] for x in text]
    command=["ffmpeg","-nostdin","-xerror","-v","error","-i",path]
    if decode:
        run(command+["-f","null","-"],check=True)
    samples=check_output(command+["-map","0:a:0","-ac","1","-ar","48000","-f","f32le","-"])
    voice=np.frombuffer(samples,dtype="<f4")
    assert len(voice)>=(total-.03)*48000 and np.max(np.abs(voice)) < 1.
    subtitles=check_output(command+["-map","0:s:0","-f","srt","-"]).decode("utf-8-sig")
    cues=[]
    for block in re.split(r"\r?\n\r?\n",subtitles.strip()):
        _,span,line=block.split("\n",2)
        begin,end=map(clock,span.strip().split(" --> "))
        assert begin<end and (not cues or begin>=cues[-1][1]-.0001)
        cues.append((begin,end,line))
    last=0.
    used=0
    for c,script in zip(chapters,text):
        start,end=map(float,(c["start_time"],c["end_time"]))
        assert abs(start-last)<.002 and start<end
        selected=[s for a,b,s in cues if a>=start and b<=end]
        used+=len(selected)
        assert normalize("".join(selected))==normalize(script["text"])
        part=voice[round(start*48000):round(end*48000)]
        active=np.flatnonzero(np.abs(part)>.01)
        assert len(active)>3000 and active[0]>4800 and len(part)-active[-1]>4800
        last=end
    assert abs(last-total)<.002 and used==len(cues)
    print(f"{video['nb_frames']} 帧、{len(chapters)} 个章节、{len(cues)} 段字幕和中文讲解通过复核。")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path",type=Path,nargs="?",default=ROOT/"deliverables/EGO-Planner仿真对比.mp4")
    ap.add_argument("--decode",action="store_true",help="also decode every video frame")
    args=ap.parse_args()
    check(args.path,args.decode)
