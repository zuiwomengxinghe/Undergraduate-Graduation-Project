"""Align local Chinese narration with video chapters and write MP4 chapter markers."""
import json
import math
import re
import mmap
import struct
from pathlib import Path
import wave

import numpy as np
from scipy.signal import resample_poly
from scipy.io import wavfile

HZ = 48000


def read_voice(path):
    with wave.open(str(path),"rb") as track:
        if track.getsampwidth()!=2 or track.getnchannels()!=1:
            raise ValueError("讲解音频须为 16 位单声道 PCM")
        samples = np.frombuffer(track.readframes(track.getnframes()), dtype="<i2").astype(float)
        rate = track.getframerate()
    voiced = np.flatnonzero(np.abs(samples)>75)
    if len(voiced)<rate/5:
        raise ValueError(str(path)+" 的有效语音过短")
    audio = samples[max(0,voiced[0]-rate//20):voiced[-1]+rate//14]
    audio = resample_poly(audio,HZ,rate)
    fade = np.sin(np.linspace(0,np.pi/2,HZ//80))**2
    audio[:len(fade)] *= fade
    audio[-len(fade):] *= fade[::-1]
    return audio*(0.80/np.abs(audio).max())


def subtitle_clock(n):
    ms=int(round(int(n)*1000/HZ))
    s,ms=divmod(ms,1000)
    m,s=divmod(s,60)
    h,m=divmod(m,60)
    return f"{h:02d}:{m:02d}:{s:02d},{ms:03d}"


def cues(text,speech,start):
    """Use SAPI punctuation pauses to keep Chinese phrases synchronized."""
    parts=re.findall(r"[^，。！？]+[，。！？]?",text)
    hop=HZ//100
    energy=np.max(np.abs(speech[:len(speech)//hop*hop].reshape(-1,hop)),axis=1)
    edges=np.diff(np.r_[0,(energy<.011).astype(int),0])
    gaps=[(a+b)*hop//2 for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1))
          if b-a>=16 and a and b<len(energy)]
    if len(gaps)!=len(parts)-1:
        # Some other installed voices run phrases together.
        widths=np.array([len(p) for p in parts])
        gaps=list(np.rint(len(speech)*np.cumsum(widths)[:-1]/widths.sum()).astype(int))
    marks=[0]+gaps+[len(speech)]
    i=0
    while i<len(parts):
        j=i+1
        while (j<len(parts) and parts[j-1].endswith("，") and
               sum(map(len,parts[i:j+1]))<=22):
            j+=1
        line="".join(parts[i:j]).rstrip("，。")
        yield start+marks[i],start+marks[j],line
        i=j


def optional_subtitles(path):
    """Clear track_enabled for captions if the MP4 muxer forced it on.

    Limit this to our small, fast-start MP4 output. Movie and chapter
    tracks are left untouched. Players may still apply user preferences.
    """
    def boxes(data, start, end):
        while start+8<=end:
            length,kind=struct.unpack_from(">I4s",data,start)
            if length<8 or start+length>end:
                raise ValueError("Unexpected box size in encoded MP4")
            yield kind,start+8,start+length
            start+=length
    with path.open("r+b") as stream:
        with mmap.mmap(stream.fileno(),0) as data:
            offsets=[]
            for kind,lo,hi in boxes(data,0,len(data)):
                if kind!=b"moov":
                    continue
                for name,a,b in boxes(data,lo,hi):
                    if name!=b"trak":
                        continue
                    track={k:(i,j) for k,i,j in boxes(data,a,b)}
                    media=dict((k,i) for k,i,_ in boxes(data,*track[b"mdia"]))
                    handler=media[b"hdlr"]+8
                    if data[handler:handler+4]==b"sbtl":
                        offsets.append(track[b"tkhd"][0]+3)
            if len(offsets)!=1:
                raise ValueError("Expected one subtitle track in the encoded MP4")
            data[offsets[0]] &= 0xfe


def prepare(clips, fps, blend, folder, voices=None):
    lines = json.loads(Path(__file__).with_name("narration.json").read_text(encoding="utf-8"))
    if len(lines)!=len(clips):
        if voices:
            raise ValueError("请使用完整回放清单，讲解文件按视频章节编号匹配。")
        return [], []
    if HZ%fps:
        raise ValueError("音频采样率与视频帧率不匹配")
    counts = [math.ceil(c.seconds*fps) for c in clips]
    total = sum(counts) + (len(counts)-1)*blend
    samples_per_frame = HZ//fps
    audio = np.zeros(total*samples_per_frame) if voices else None
    meta = [";FFMETADATA1"]
    subs = []
    cursor = 0
    for i,(n,item) in enumerate(zip(counts,lines),1):
        last = cursor+n+(blend if i<len(counts) else 0)
        meta += ["[CHAPTER]",f"TIMEBASE=1/{fps}",f"START={cursor}",f"END={last}",
                 "title="+item["name"]]
        msg=f"{i:02d}   {cursor/fps:6.2f} s   {item['name']}    {n/fps:.2f} s"
        if voices:
            speech=read_voice(voices/f"{i:02d}.wav")
            room=n*samples_per_frame-len(speech)
            if room < .42*HZ:
                raise ValueError(f"第 {i} 段讲解与画面时长不符，剩余 {room/HZ:.2f} s")
            start=cursor*samples_per_frame+min(round(.88*HZ),room//3)
            audio[start:start+len(speech)] = speech
            subs.extend(cues(item["text"],speech,start))
            msg+=f"    语音 {len(speech)/HZ:.2f} s"
        print(msg,flush=True)
        cursor=last
    metadata=folder/"chapters.ffmeta"
    metadata.write_text("\n".join(meta)+"\n",encoding="utf-8")
    sources=["-f","ffmetadata","-i",str(metadata)]
    streams=["-map","0:v:0","-map_chapters","1"]
    if voices:
        wav=folder/"voice.wav"
        wavfile.write(str(wav),HZ,np.rint(32767*audio).astype("<i2"))
        srt=folder/"captions.srt"
        srt.write_text("".join(f"{i}\n{subtitle_clock(a)} --> {subtitle_clock(b)}\n{line}\n\n"
                               for i,(a,b,line) in enumerate(subs,1)),encoding="utf-8")
        sources+=["-i",str(wav),"-f","srt","-i",str(srt)]
        streams+=["-map","2:a:0","-c:a","aac","-b:a","128k","-metadata:s:a:0","language=zho",
                  "-metadata:s:a:0","title=中文讲解",
                  "-map","3:s:0","-c:s","mov_text","-disposition:s:0","0",
                  "-metadata:s:s:0","language=zho","-metadata:s:s:0","handler_name=中文讲解字幕"]
    return sources, streams
