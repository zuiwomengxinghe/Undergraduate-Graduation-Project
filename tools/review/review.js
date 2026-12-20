"use strict";
const byId=id=>document.getElementById(id);
const label=(id,value)=>byId(id).textContent=value;
const secs=t=>t.toFixed(2);
const fmt=(v,n=2)=>v==null?"—":v.toFixed(n);
const colors=palette;
let groups, pair=null, time=0, duration=1, rate=1;
let playing=false, last=0, activeRequest=0, pending=0, action=null;
let scratch, chartArea, currentMap="", currentData=new Float32Array(0);
const plot=byId("plot"), loading=byId("loading");
const screen3d=new Viewport(byId("ink"), byId("cloud"), schedule);
const form=[byId("series"),byId("map"),byId("pair")];
const tabValue=(name,key,value)=>{
  for(const el of byId(name).querySelectorAll("button")) el.setAttribute("aria-pressed",String(el.dataset[key]===value));
};

function parseOdom(text) {
  const rows=text.trim().split("\n");
  const out=[];
  let length=0;
  for(let i=1;i<rows.length;i++) {
    const a=rows[i].split(",").map(Number);
    if(a.length!==14 || a.some(x=>!Number.isFinite(x))) throw Error("里程计数据格式错误");
    const p=a.slice(1,4);
    if(i>1) length+=norm(delta(p,out[out.length-1].p));
    const raw=a.slice(7,11),size=norm(raw);
    if(!(size>0)) throw Error("姿态四元数无效");
    out.push({t:a[0],p,v:a.slice(4,7),q:raw.map(x=>x/size),length});
  }
  return out;
}

function findIndex(array,t) {
  let lo=-1,hi=array.length;
  while(hi-lo>1) {
    const m=Math.floor((lo+hi)/2);
    if(array[m].t<=t) lo=m;
    else hi=m;
  }
  return lo;
}

function state(run,t) {
  const track=run.track;
  const index=Math.max(0,findIndex(track,t));
  const a=track[index],b=track[Math.min(index+1,track.length-1)];
  const u=b.t>a.t ? clamp((t-a.t)/(b.t-a.t),0,1) : 0;
  const v=a.v.map((x,j)=>mix(x,b.v[j],u));
  const p=a.p.map((x,j)=>mix(x,b.p[j],u));
  const q=orientation(a.q,b.q,u);
  const number=findIndex(run.splines,t)+1;
  let active=run.splines[number-1];
  if(active && t>active.t+(active.ctrl.length-3)*active.h) active=null;
  return {p,q,speed:norm(v),length:mix(a.length,b.length,u),
          track,index,t,number,active,done:t>=run.elapsed};
}

function live(s,i) {
  const run=pair.runs[i];
  const values=byId("live"+i).querySelectorAll("strong");
  for(const [j,num] of [s.speed,s.p[2],s.length].entries()) values[j].textContent=fmt(num);
  label("state"+i,s.done?(run.arrived?"已抵达":"到时停止"):(s.active?"跟踪中":"悬停"));
  const source=({ego:"反弹优化",bend:"转弯拟合",restart:"重新起步",finish:"终点短接",brake:"受约束制动"})[s.active?.src];
  const text=(s.active?.change ? "细搜索 · " : "")+(source || (s.done?"记录结束":(s.active?"局部样条":"等待更新")));
  label("detail"+i,"已发布 "+s.number+" / "+run.splines.length+" 条  ·  "+text);
}

function scores() {
  const table=byId("metrics");
  table.replaceChildren();
  const [a,b]=pair.runs;
  const metrics=[
    ["抵达时间 (s)",r=>r.arrived?fmt(r.elapsed):"超时"],
    ["分段积分 (m²/s⁵)",r=>fmt(r.integral,1)],
    ["跟踪均方根误差 (cm)",r=>r.error===null?"—":fmt(r.error*100)],
    ["最小包围球余量 (cm)",r=>fmt(r.gap*100),"gap"],
    ["桨盘相交样点",r=>String(r.hits),"hit"],
    ["抵达并通过几何复核",r=>r.clean?"通过":(r.arrived?"相交":"超时")],
  ];
  for(const [key,fn,mark] of metrics) {
    const tr=table.insertRow();
    tr.insertCell().textContent=key;
    for (const [i,run] of pair.runs.entries()) {
      const cell=tr.insertCell();
      if(mark==="gap" || (mark==="hit" && run.hits>0)) {
        const instant=mark==="gap"?run.gap_time:run.hit;
        const button=document.createElement("button");
        button.className=i?"mint":"orange";
        button.textContent=fn(run);
        button.title=(mark==="gap"?"包围球余量最小":"桨盘首次相交")+"，定位至 "+secs(instant)+" s";
        button.onclick=()=>{
          const mode=i?"guard":"base";
          play(false);
          time=instant;
          screen3d.reset(mode);
          screen3d.zoom=1.9;
          tabValue("views","view",mode);
        };
        cell.append(button);
      } else cell.textContent=fn(run);
    }
  }
  if (a.arrived && b.arrived && a.integral>0 && b.integral!==null) {
    const d=100*(1-b.integral/a.integral);
    label("result","分段积分"+(d>=0?"降低 ":"增加 ")+fmt(Math.abs(d),1)+"%   ·   "+
                   (b.elapsed<=a.elapsed?"快 ":"慢 ")+fmt(Math.abs(b.elapsed-a.elapsed))+" s");
  } else {
    const remaining=r=>r.arrived?"抵达":"差 "+fmt(r.end_error)+" m";
    label("result","原版"+remaining(a)+"   ·   改进版"+remaining(b));
  }
}

function moments() {
  const items=[];
  const menu=byId("events");
  for(const [i,r] of pair.runs.entries()) {
    const who=i?"改进版":"原版";
    const firstBend=r.splines.find(s=>s.src==="bend");
    const add=(t,text)=>items.push({i,t,text,who});
    if(r.splines.length) add(r.splines[0].t,"首次发布");
    if(r.hit!=null) add(r.hit,"首次桨盘相交");
    add(r.gap_time,"包围球余量最小");
    for(const s of r.splines) {
      if(s.change) add(s.t,"细搜索  "+fmt(s.change[0])+" → "+fmt(s.change[1])+" m");
      if(s.src==="finish") add(s.t,"终点短接");
      if(s.src==="restart") add(s.t,"静止起步");
      if(s.src==="brake") add(s.t,"受约束制动");
      if(s===firstBend) add(s.t,"首次转弯拟合");
    }
    if(r.splines.length>1 && r.splines[r.splines.length-1].src!=="finish")
      add(r.splines[r.splines.length-1].t,"末次发布");
    add(r.elapsed,r.arrived?"抵达终点":"到达时限");
  }
  items.sort((a,b)=>a.t-b.t);
  menu.replaceChildren(new Option("定位至飞行事件  ("+items.length+")",""));
  for(const [j,x] of items.entries())
    menu.add(new Option(secs(x.t)+" s　"+x.who+" · "+x.text,String(j)));
  menu.disabled=false;
  menu.onchange=()=>{
    if(menu.value==="" || !pair) return;
    const {t,i}=items[Number(menu.value)];
    const mode=i?"guard":"base";
    play(false);
    time=clamp(t,0,duration);
    screen3d.reset(mode);
    tabValue("views","view",mode);
    menu.selectedIndex=0;
    menu.blur();
  };
}

function chartNumber(key,row) {
  if(key==="altitude") return row.p[2];
  if(key==="remaining") return norm(delta(row.p,pair.inputs.goal));
  return row.speed??norm(row.v);
}

function graph() {
  const w=plot.clientWidth,h=plot.clientHeight,dpr=Math.min(2,window.devicePixelRatio||1);
  scratch=document.createElement("canvas");
  plot.width=scratch.width=Math.round(w*dpr);
  plot.height=scratch.height=Math.round(h*dpr);
  const g=scratch.getContext("2d");
  g.scale(dpr,dpr);
  const key=byId("quantity").value;
  const series=pair.runs.map(r=>key==="integral" ? r.profile : r.track.map(pt=>[pt.t,chartNumber(key,pt)]));
  const step={speed:.5,altitude:.5,remaining:5,integral:50}[key];
  let peak=step;
  for(const curve of series) for(const [,v] of curve) peak=Math.max(peak,v);
  peak=Math.ceil(peak/step)*step;
  const left=peak>=1000?39:34;
  const x=t=>left+t/duration*(w-left-19);
  const y=v=>h-21-v/peak*(h-31);
  chartArea={x,y,dpr,w,h,key};
  g.font="11px 'Segoe UI',sans-serif";
  g.fillStyle="#a5bacb";
  g.textAlign="right";
  for(const j of [0,peak/2,peak]) {
    stroke(g,[[left,y(j)],[x(duration),y(j)]],"#2d4253");
    g.fillText(String(j),left-6,y(j)+4);
  }
  const tick=[1,2,3,4,5,10,15,20,30].find(k=>duration/k<(w-15)/68)||30;
  g.textAlign="center";
  for(let t=0;t<=duration;t+=tick) {
    stroke(g,[[x(t),8],[x(t),h-20]],"#213748");
    g.fillText(t+" s",x(t),h-4);
  }
  for(const [i,run] of pair.runs.entries()) {
    const pts=series[i].map(([t,v])=>[x(t),y(v)]);
    stroke(g,pts,colors[i],1.7);
    for(const item of run.splines)
      stroke(g,[[x(item.t),1+i*4],[x(item.t),4+i*4]],colors[i],1.2);
  }
}

function drawFrame() {
  const states=pair.runs.map(r=>state(r,time));
  screen3d.paint(states,byId("history").checked,byId("reference").checked);
  for(const [i,current] of states.entries()) live(current,i);
  label("now",secs(time));
  if(!scratch || !chartArea) graph();
  const {dpr,w,h,x,y,key}=chartArea;
  const g=plot.getContext("2d");
  g.setTransform(dpr,0,0,dpr,0,0);
  g.clearRect(0,0,w,h);
  g.drawImage(scratch,0,0,w,h);
  stroke(g,[[x(time),0],[x(time),h-19]],"#f0f7ff",1.2);
  for(const [i,current] of states.entries()) {
    const value=key==="integral"?integralAt(pair.runs[i].profile,time):chartNumber(key,current);
    label("value"+i,fmt(value,key==="integral"?1:2));
    if(time>pair.runs[i].elapsed+.01) continue;
    g.beginPath();
    g.arc(x(time),y(value),4,0,TAU);
    g.fillStyle=colors[i];g.fill();
    g.strokeStyle="#102035";g.lineWidth=1;g.stroke();
  }
  plot.setAttribute("aria-valuenow",secs(time));
}

function play(value) {
  playing=value;
  if(value && time>=duration) time=0;
  last=performance.now();
  byId("symbol").setAttribute("d",value?"M5 4H10V20H5Z M14 4H19V20H14Z":"M6 3L21 12L6 21Z");
  byId("play").setAttribute("aria-label",value?"暂停":"播放");
  schedule();
}

function schedule() {
  if(!pending) pending=requestAnimationFrame(refresh);
}
function refresh(now) {
  pending=0;
  if(!pair) return;
  if(playing) {
    time=clamp(time+Math.max(0,now-last)*.001*rate,0,duration);
    last=now;
    if(time===duration) play(false);
    else schedule();
  }
  drawFrame();
}

function options(select,items,key,display,preferred) {
  select.replaceChildren();
  for (const x of items) select.add(new Option(display(x),key(x)));
  if([...select.options].some(opt=>opt.value===preferred)) select.value=preferred;
  select.disabled=items.length<2;
}
async function get(path,method) {
  const r=await fetch("/api/"+path);
  if(!r.ok) throw Error(path+" 读取失败 ("+r.status+")");
  return r[method]();
}
async function choose(level,preferred=null,startTime=null) {
  const request=++activeRequest;
  play(false);
  pair=null;
  const [group,scene,fid]=form;
  if(level===0) options(group,groups,g=>g.id,g=>g.title,preferred?.group);
  const collection=groups.find(g=>g.id===group.value);
  if(level<=1) options(scene,collection.scenes,g=>g.id,g=>g.title,preferred?.scene||scene.value);
  const item=collection.scenes.find(m=>m.id===scene.value);
  if(level<=2) options(fid,item.flights,f=>f.id,f=>"第 "+f.number+" 对",preferred?.id);
  const id=fid.value;
  label("loading","正在读取飞行记录…");
  loading.hidden=false;
  byId("play").disabled=true;
  byId("events").disabled=true;
  try {
    const xyz=item.id===currentMap ? currentData :
              (item.id.startsWith("forest") || item.id.startsWith("perlin") ?
                get("map/"+item.id,"arrayBuffer").then(z=>new Float32Array(z)) : new Float32Array(0));
    const [obj,base,guard,data]=await Promise.all([get("pair/"+id,"json"),
      get("odom/"+id+"/base","text"),get("odom/"+id+"/guard","text"),xyz]);
    if(request!==activeRequest) return;
    currentMap=item.id;currentData=data;
    pair=obj;
    pair.runs[0].track=parseOdom(base);
    pair.runs[1].track=parseOdom(guard);
    for(const run of pair.runs) run.profile=jerkProfile(run.splines,run.elapsed);
    duration=Math.max(...pair.runs.map(r=>r.elapsed));
    time=clamp(startTime??.38*duration,0,duration);
    window.history.replaceState(null,"","#"+id+(startTime==null?"":"@"+time));
    byId("height").max=pair.inputs.boxes?Math.max(...pair.inputs.boxes.map(b=>b[5])):3;
    byId("height").value=byId("height").max;
    altitude();
    screen3d.init(pair.inputs,data);
    tabValue("views","view","overview");
    label("sceneName",item.title);
    label("source",pair.inputs.boxes ? pair.inputs.boxes.length+" 处障碍" : (data.length/3).toLocaleString("en-US")+" 点");
    label("label1",collection.method);
    label("duration",secs(duration));
    label("status","起终点直线距离 "+fmt(screen3d.span)+" m   ·   机体按视图放大显示   ·   拖动曲线定位，短线表示样条发布时刻");
    plot.setAttribute("aria-valuemax",secs(duration));
    scores();
    moments();
    graph();
    drawFrame();
    loading.hidden=true;
    byId("play").disabled=false;
  } catch(err) {
    if(request!==activeRequest) return;
    pair=null;
    label("loading","加载失败，请检查数据文件。"+err.message);
    console.error(err);
  }
}
function altitude() {
  screen3d.cap=Number(byId("height").value);
  label("cap",screen3d.cap.toFixed(1)+" m");
  schedule();
}

function bind() {
  for(const [j,el] of form.entries()) el.onchange=()=>choose(j+1);
  byId("play").onclick=()=>play(!playing);
  byId("reset").onclick=()=>screen3d.reset(screen3d.mode);
  for (const opt of byId("views").children) opt.onclick=()=>{
    screen3d.reset(opt.dataset.view);
    tabValue("views","view",opt.dataset.view);
  };
  for (const opt of byId("speeds").children) opt.onclick=()=>{
    rate=Number(opt.dataset.rate);tabValue("speeds","rate",opt.dataset.rate);
  };
  byId("quantity").onchange=()=>{
    scratch=null;
    byId("quantity").blur();
    schedule();
  };
  byId("height").oninput=altitude;
  for (const key of ["history","reference"]) byId(key).onchange=schedule;
  for(const i of [0,1]) {
    for(const key of ["速率 m/s","高度 m","航程 m"]) {
      const box=document.createElement("span");
      const name=document.createElement("small");
      name.textContent=key;
      box.append(document.createElement("strong"),name);
      byId("live"+i).append(box);
    }
  }
  const move=e=>{
    if(!pair || !chartArea) return;
    const {x}=chartArea;
    const offset=e.clientX-plot.getBoundingClientRect().left;
    time=clamp((offset-x(0))/(x(duration)-x(0))*duration,0,duration);
    schedule();
  };
  plot.onpointerdown=e=>{
    if(!pair) return;
    action={resume:playing};
    plot.setPointerCapture(e.pointerId);
    play(false);
    move(e);
  };
  plot.onpointermove=e=>{if(action) move(e)};
  plot.onlostpointercapture=()=>{
    if(action?.resume && time<duration) play(true);
    action=null;
  };
  document.addEventListener("keydown",e=>{
    if(!pair || e.ctrlKey || e.altKey || ["INPUT","SELECT"].includes(e.target.tagName)) return;
    if(e.key===" ") play(!playing);
    else if(["ArrowLeft","ArrowRight","Home","End"].includes(e.key)) {
      play(false);
      if(e.key==="Home" || e.key==="End") time=e.key==="Home"?0:duration;
      else time=clamp(time+ (e.key==="ArrowLeft"?-1:1)*(e.shiftKey ? .05 : .5),0,duration);
    } else return;
    e.preventDefault();
  });
  document.addEventListener("visibilitychange",()=>{if(document.hidden) play(false)});
  const resize=new ResizeObserver(()=>{scratch=null;schedule()});
  resize.observe(plot);
  resize.observe(byId("stage"));
}

async function start() {
  try {
    bind();
    groups=await get("catalog","json");
    const fromLink=()=>{
      const [id,seconds]=location.hash.slice(1).split("@");
      const startTime=seconds!==undefined && Number.isFinite(+seconds)?+seconds:null;
      const [group,rest]=id.split("-");
      const scene=rest?.split("_")[0];
      return choose(0,{group,scene,id},startTime);
    };
    window.addEventListener("hashchange",fromLink);
    await fromLink();
  } catch(e) {
    label("loading","数据目录读取失败。"+e.message);
    console.error(e);
  }
}
start();
