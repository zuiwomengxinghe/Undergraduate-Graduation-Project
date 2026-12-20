"use strict";

// A shared orthographic projection keeps grid, sampled positions and the point cloud aligned.
const palette = ["#ffb24c", "#52eac5"];
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const mix = (a,b,f) => a+(b-a)*f;
const delta = (a,b) => a.map((v,i) => v-b[i]);
const norm = v => Math.hypot(...v);
const TAU = Math.PI*2;

class Cloud {
  constructor(canvas) {
    this.canvas = canvas;
    this.gl = canvas.getContext("webgl2", {preserveDrawingBuffer:true, antialias:false, alpha:true});
    if (!this.gl) {
      this.flat = canvas.getContext("2d");
      return;
    }
    const gl = this.gl;
    const shader = (kind, text) => {
      const s = gl.createShader(kind);
      gl.shaderSource(s,text);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s));
      return s;
    };
    const program = gl.createProgram();
    gl.attachShader(program, shader(gl.VERTEX_SHADER, `#version 300 es
      layout(location=0) in vec3 xyz;
      uniform vec3 origin;
      uniform vec4 attitude;
      uniform vec2 scale;
      uniform float cap, size;
      out vec3 rgb;
      void main() {
        vec3 p=xyz-origin;
        float depth=dot(p.xy, attitude.yx);
        float h=xyz.z;
        float dx=dot(p.xy,vec2(attitude.x,-attitude.y));
        float dy=depth*attitude.z+p.z*attitude.w;
        vec3 projected=vec3(scale*vec2(dx,dy), (depth*attitude.w-p.z*attitude.z)*.012);
        gl_Position=vec4(projected,1.);
        if(h<-.00001 || h>cap+.00001) gl_Position=vec4(3.,3.,3.,1.);
        gl_PointSize=size;
        rgb=mix(vec3(.145,.26,.38), vec3(.53,.73,.86), clamp(h/3.,0.,1.));
        rgb*=.91+.07*sin(13.*xyz.x+7.*xyz.y)+.05*cos(20.*h+xyz.y);
      }`));
    gl.attachShader(program, shader(gl.FRAGMENT_SHADER,`#version 300 es
      precision mediump float;
      in vec3 rgb;
      out vec4 color;
      void main() {
        vec2 d=gl_PointCoord-vec2(.5);
        if(dot(d,d)>.248) discard;
        color=vec4(rgb*(1.05-.48*dot(d,d)-.22*(d.y+d.x)),1.);
      }`));
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    gl.enable(gl.DEPTH_TEST);
    gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0,3,gl.FLOAT,false,12,0);
    this.u = name => gl.getUniformLocation(program,name);
  }
  upload(xyz) {
    this.xyz=xyz;
    this.key="";
    if (this.gl) this.gl.bufferData(this.gl.ARRAY_BUFFER,xyz,this.gl.STATIC_DRAW);
  }
  render(c) {
    const {canvas,gl,xyz} = this;
    const {w,h,s,center,a,b,cap,dpr} = c;
    const key = [w,h,dpr,s,a,b,cap,...center].join();
    if (key===this.key) return;
    this.key=key;
    if (gl) {
      gl.viewport(0,0,canvas.width,canvas.height);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.uniform3fv(this.u("origin"), center);
      gl.uniform4f(this.u("attitude"), Math.cos(a),Math.sin(a),Math.sin(b),Math.cos(b));
      gl.uniform2f(this.u("scale"), 2*s/w,2*s/h);
      gl.uniform1f(this.u("cap"),cap);
      gl.uniform1f(this.u("size"),Math.max(1.35,.106*s*dpr));
      gl.drawArrays(gl.POINTS,0,xyz.length/3);
      return;
    }
    // Software fallback samples the very same XYZ buffer, in elevation bands.
    const ctx=this.flat;
    ctx.setTransform(dpr,0,0,dpr,0,0);
    ctx.clearRect(0,0,w,h);
    const stride=3*Math.max(1,Math.ceil(xyz.length/350000));
    const r=Math.max(1.4,s*.115);
    for(let band=0;band<4;band++) {
      ctx.fillStyle=["#29445e","#406181","#577b9c","#739cb7"][band];
      for (let i=0;i<xyz.length;i+=stride) {
        const z=xyz[i+2];
        if (z>cap || z<0 || Math.min(3,Math.floor(z/.75))!==band) continue;
        const [x,y]=c.p([xyz[i],xyz[i+1],z]);
        if (x>=-r && x<w+r && y>=-r && y<h+r) ctx.fillRect(x-r*.5,y-r*.5,r,r);
      }
    }
  }
}

function stroke(ctx, pts, color, width=1, dash=[]) {
  if(pts.length<2) return;
  ctx.beginPath();
  ctx.moveTo(...pts[0]);
  for(let i=1;i<pts.length;i++) ctx.lineTo(...pts[i]);
  ctx.strokeStyle=color;
  ctx.lineWidth=width;
  ctx.setLineDash(dash);
  ctx.stroke();
  ctx.setLineDash([]);
}

function polygon(ctx, pts, fill, edge) {
  ctx.fillStyle=fill;
  ctx.beginPath();
  for (const xy of pts) ctx.lineTo(...xy);
  ctx.closePath();
  ctx.fill();
  if(edge) {
    ctx.strokeStyle=edge;
    ctx.lineWidth=1;
    ctx.stroke();
  }
}

function textAt(ctx, msg, xy, color="#e7f0f6", align="center", size=12) {
  ctx.font="500 "+size+"px 'Segoe UI', 'Microsoft YaHei UI', sans-serif";
  ctx.textAlign=align;
  ctx.lineWidth=4;
  ctx.strokeStyle="#0c1827e0";
  ctx.strokeText(msg,...xy);
  ctx.fillStyle=color;
  ctx.fillText(msg,...xy);
}

// On each knot span jerk is constant. Keep the fraction executed before the next
// publication, and keep the integral flat between a spline's end and its replacement.
function jerkProfile(splines, elapsed) {
  const points=[[0,0]];
  let total=0;
  for(const [i,s] of splines.entries()) {
    const q=s.ctrl, h=s.h;
    const end=Math.min(elapsed,splines[i+1]?.t??elapsed,s.t+(q.length-3)*h);
    if(s.t>points[points.length-1][0] && s.t<=elapsed) points.push([s.t,total]);
    for(let k=0;k<q.length-3;k++) {
      const begin=s.t+k*h, stop=Math.min(s.t+(k+1)*h,end);
      if(begin>=end) break;
      let squared=0;
      for(let j=0;j<3;j++) {
        const d=q[k+3][j]-3*q[k+2][j]+3*q[k+1][j]-q[k][j];
        squared+=d*d;
      }
      total+=squared*(stop-begin)/(h**6);
      points.push([stop,total]);
    }
  }
  if(elapsed>points[points.length-1][0]) points.push([elapsed,total]);
  return points;
}

// Match the straight position interpolation and the shortest attitude arc in
// analysis/swept.py. Work with unit quaternions even after CSV rounding.
function orientation(a,b,u) {
  const dot=clamp(a.reduce((s,x,j)=>s+x*b[j],0),-1,1);
  const sign=dot<0?-1:1;
  const theta=Math.acos(Math.abs(dot));
  const weight=f=>theta<1e-8?f:Math.sin(theta*f)/Math.sin(theta);
  const wa=weight(1-u),wb=weight(u)*sign;
  const q=a.map((x,j)=>wa*x+wb*b[j]);
  const len=norm(q);
  return q.map(x=>x/len);
}

function integralAt(points,t) {
  let a=0,b=points.length-1;
  if(t<=points[0][0]) return points[0][1];
  if(t>=points[b][0]) return points[b][1];
  while(b-a>1) {
    const mid=(a+b)>>1;
    if(points[mid][0]<=t) a=mid;
    else b=mid;
  }
  return mix(points[a][1],points[b][1],(t-points[a][0])/(points[b][0]-points[a][0]));
}

function splinePoint(s,t) {
  const v=clamp((t-s.t)/s.h,0,s.ctrl.length-3);
  const i=Math.min(Math.floor(v),s.ctrl.length-4);
  const u=v-i;
  const weights=[(1-u)**3,4-6*u*u+3*u**3,1+3*u+3*u*u-3*u**3,u**3];
  return [0,1,2].map(j=>weights.reduce((sum,w,k)=>sum+w*s.ctrl[k+i][j],0)/6);
}

// Body axes from ROS xyzw, propeller hubs at (+/-0.26,0) and (0,+/-0.26) m.
function drone(ctx,c,state,color) {
  const [x,y,z,w]=state.q;
  const ex=[1-2*(y*y+z*z),2*(x*y+z*w),2*(x*z-y*w)];
  const ey=[2*(x*y-z*w),1-2*(x*x+z*z),2*(y*z+x*w)];
  const scale=Math.max(1,12/(.26*c.s));
  const point=(dx,dy) => c.p(state.p.map((v,i)=>v+scale*(dx*ex[i]+dy*ey[i])));
  const hub=point(0,0);
  stroke(ctx,[c.p([state.p[0],state.p[1],0]),hub],color+"aa",1,[3,3]);
  ctx.save();
  ctx.shadowColor="#050b13";
  ctx.shadowBlur=4;
  for (let i=0;i<4;i++) {
    const dx=.26*Math.cos(i*TAU/4), dy=.26*Math.sin(i*TAU/4);
    const edge=point(dx,dy);
    stroke(ctx,[hub,edge],"#101a26",5);
    stroke(ctx,[hub,edge],i===0?color:"#f5fbff",2.4);
    const ring=Array.from({length:22},(_,k)=>point(dx+.062*Math.cos(TAU*k/22),dy+.062*Math.sin(TAU*k/22)));
    polygon(ctx,ring,"#16283ad9",color);
  }
  polygon(ctx,[point(.15,0),point(-.07,.092),point(-.095,0),point(-.07,-.092)],color,"#ffffff");
  ctx.restore();
}

class Viewport {
  constructor(ink,cloud,refresh) {
    this.ink=ink;
    this.ctx=ink.getContext("2d");
    this.cloud=new Cloud(cloud);
    this.refresh=refresh;
    this.mode="overview";
    this.drag=null;
    this.cap=3;
    this.bind();
  }
  init(inputs,xyz) {
    this.inputs=inputs;
    this.sparse=!!inputs.boxes;
    this.span=norm(delta(inputs.goal,inputs.start));
    this.cloud.upload(xyz);
    this.reset("overview");
  }
  reset(mode) {
    this.mode=mode;
    this.a=mode==="top"?0:.105;
    this.b=mode==="top"?Math.PI/2:.78;
    this.zoom=1;
    this.shift=[0,0,0];
    this.refresh();
  }
  bind() {
    const el=this.ink;
    el.oncontextmenu=e=>e.preventDefault();
    el.onpointerdown=e=>{
      el.setPointerCapture(e.pointerId);
      this.drag={x:e.clientX,y:e.clientY,pan:e.button===2||e.shiftKey};
    };
    el.onpointermove=e=>{
      if(!this.drag || !this.c) return;
      const dx=e.clientX-this.drag.x, dy=e.clientY-this.drag.y;
      if(this.drag.pan) {
        const u=dx/this.c.s,v=dy/(this.c.s*Math.sin(this.b));
        this.shift[0]+=v*Math.sin(this.a)-u*Math.cos(this.a);
        this.shift[1]+=u*Math.sin(this.a)+v*Math.cos(this.a);
      } else {
        this.a+=dx*.005;
        this.b=clamp(this.b+dy*.005,.13,Math.PI/2);
      }
      this.drag.x=e.clientX;
      this.drag.y=e.clientY;
      this.refresh();
    };
    el.onlostpointercapture=()=>this.drag=null;
    el.ondblclick=()=>this.reset(this.mode);
    el.addEventListener("wheel",e=>{
      e.preventDefault();
      this.zoom=clamp(this.zoom*Math.exp(-e.deltaY*.0014),.55,7);
      this.refresh();
    },{passive:false});
  }
  camera(states) {
    const dpr=Math.min(2,window.devicePixelRatio||1);
    const {clientWidth:w,clientHeight:h}=this.ink;
    for(const el of [this.ink,this.cloud.canvas]) {
      if(el.width!==Math.round(w*dpr) || el.height!==Math.round(h*dpr)) {
        el.width=Math.round(w*dpr);
        el.height=Math.round(h*dpr);
      }
    }
    const {a,b,mode,cap}=this;
    const follow=mode==="base"?0:(mode==="guard"?1:-1);
    const aim=follow<0 ? this.inputs.start.map((v,i)=>(v+this.inputs.goal[i])/2) : states[follow].p;
    const center=aim.map((v,i)=>v+this.shift[i]);
    const s=this.zoom*(follow<0 ? Math.min(w/(this.span*1.175), h/(this.sparse?8.6:17.8))
                               : Math.min(w/9.5,h/6.4));
    const ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b);
    const p=point=>{
      const x=point[0]-center[0],y=point[1]-center[1],z=point[2]-center[2];
      return [w/2+s*(ca*x-sa*y),h/2-s*((sa*x+ca*y)*sb+z*cb)];
    };
    return {w,h,dpr,s,center,a,b,cap,p,follow};
  }
  terrain(g,c) {
    const {p,s}=c;
    const end=this.sparse?9:20;
    const step=s<23?2:1;
    for(let i=-end;i<=end;i+=step) {
      const tint=i===0?"#97c2de4d":"#789aba22";
      stroke(g,[p([-end,i,0]),p([end,i,0])],tint);
      stroke(g,[p([i,-end,0]),p([i,end,0])],tint);
    }
    for (const [x1,y1,z1,x2,y2,z2] of this.inputs.boxes||[]) {
      if(c.cap<=z1) continue;
      const z=Math.min(c.cap,z2);
      const footprint=[[x1,y1],[x2,y1],[x2,y2],[x1,y2]];
      const bottom=footprint.map(xy=>p([...xy,z1]));
      const roof=footprint.map(xy=>p([...xy,z]));
      for(let i=0;i<4;i++){
        const k=(i+1)%4;
        if(bottom[k][0]<bottom[i][0]) continue;
        polygon(g,[bottom[i],bottom[k],roof[k],roof[i]],i%2?"#3b6081c2":"#345578c9","#799fbd");
      }
      polygon(g,roof,"#6b92b5e0","#94c0df");
    }
    const [x,y]=p(this.inputs.start),[u,v]=p(this.inputs.goal);
    g.beginPath();g.arc(x,y,6,0,TAU);
    g.fillStyle="#162938";g.fill();g.strokeStyle="#fff";g.lineWidth=2;g.stroke();
    polygon(g,[[u,v-9],[u+9,v],[u,v+9],[u-9,v]],"#132131","#fff");
    polygon(g,[[u,v-4],[u+4,v],[u,v+4],[u-4,v]],"#fff");
    textAt(g,"起点",[x,y+28]);
    textAt(g,"目标",[u,v-16]);
  }
  axes(g,c) {
    const {h,w,s,p,center}=c;
    const size=Math.min(w*.21,126);
    const scale=[10,5,2,1,.5,.2,.1,.05].find(n=>s*n<size)||.05;
    const x=24,y=h-26;
    stroke(g,[[x,y-3],[x,y+2],[x+scale*s,y+2],[x+scale*s,y-3]],"#d5e3ec",1.4);
    textAt(g,scale+" m",[x+scale*s/2,y-6]);
    if(w>520) {
      const o=p(center);
      for(let j=0;j<3;j++) {
        const vector=delta(p(center.map((t,i)=>t+(i===j?1:0))),o);
        if (norm(vector)/s<.2) continue;
        const tip=l=>[38+vector[0]*l/s,h-82+vector[1]*l/s];
        stroke(g,[tip(0),tip(21)],["#d49e73","#65c3ac","#82b6dc"][j],1.8);
        textAt(g,"xyz"[j],tip(30),"#cee4f3");
      }
    }
  }
  paint(states,history,reference) {
    const c=this.c=this.camera(states),g=this.ctx;
    const {dpr,w,h,p}=c;
    this.cloud.render(c);
    g.setTransform(dpr,0,0,dpr,0,0);
    g.clearRect(0,0,w,h);
    g.lineCap=g.lineJoin="round";
    this.terrain(g,c);
    for(let i=0;i<2;i++) {
      const color=palette[i], r=states[i];
      if(history) {
        const prev=[];
        for(let j=0;j<r.index;j+=4) prev.push(p(r.track[j].p));
        prev.push(p(r.p));
        stroke(g,prev,"#081321c4",5.8);
        stroke(g,prev,color,3.1);
      }
      if(reference && r.active) {
        const s=r.active, until=s.t+(s.ctrl.length-3)*s.h;
        const seg=[];
        for(let t=r.t;t<until;t+=.025) seg.push(p(splinePoint(s,t)));
        seg.push(p(splinePoint(s,until)));
        stroke(g,seg,"#0a1324c4",4.6,[6,5]);
        stroke(g,seg,color,2.2,[6,5]);
      }
    }
    for(let i=0;i<2;i++) drone(g,c,states[i],palette[i]);
    this.axes(g,c);
  }
}

if (typeof module !== "undefined" && module.exports) module.exports = {splinePoint,jerkProfile,integralAt,orientation};
