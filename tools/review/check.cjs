// Optional Node.js consistency check. Use the on-screen B-spline evaluator on every command.
"use strict";
const fs = require("fs");
const path = require("path");
const {gunzipSync} = require("zlib");
const assert = require("assert").strict;
const {splinePoint,jerkProfile,integralAt,orientation} = require("./scene.js");
const root = path.resolve(__dirname, "../../results");

for(const t of [0,.125,.25,.5,.75,.9,1]) {
  const v=orientation([0,0,0,1],[0,0,-Math.sin(1.45),-Math.cos(1.45)],t);
  assert(Math.abs(v[2]-Math.sin(1.45*t))<1e-12);
  assert(Math.abs(v[3]-Math.cos(1.45*t))<1e-12);
  assert(Math.abs(orientation([0,0,0,1],[0,0,0,-1],t)[3]-1)<1e-12);
}
// A single nonzero third difference, interrupted halfway through a span.
const fixture=[{t:1,h:1,ctrl:[[0,0,0],[0,0,0],[0,0,0],[1,2,-2]]},
               {t:1.5,h:1,ctrl:[[1,2,3],[1,2,3],[1,2,3],[1,2,3]]}];
assert.deepEqual([0,.5,1,1.25,1.5,2,2.8,3].map(t=>integralAt(jerkProfile(fixture,3),t)),
                 [0,0,0,2.25,4.5,4.5,4.5,4.5]);
let commands=0, runs=0, max=0, maxIntegral=0;
for (const section of fs.readdirSync(root)) {
  const dir=path.join(root,section);
  if (!fs.existsSync(path.join(dir,"flights.csv"))) continue;
  const csv=fs.readFileSync(path.join(dir,"flights.csv"),"utf8").trim().split(/\r?\n/);
  const field=csv.shift().split(",").indexOf("reference_jerk");
  assert(field>=0);
  const expected=new Map(csv.map(line=>{const row=line.split(",");return [row[0],Number(row[field])]}));
  for (const name of fs.readdirSync(dir)) {
    const trial=path.join(dir,name);
    const meta=path.join(trial,"mission.json");
    if (!fs.existsSync(meta)) continue;
    const m=JSON.parse(fs.readFileSync(meta,"utf8"));
    const specs=m.splines.map(s=>({t:s.t,h:s.knots[4]-s.knots[3],ctrl:s.controls}));
    const curve=jerkProfile(specs,m.elapsed);
    for(let k=1;k<curve.length;k++) {
      assert(curve[k][0]>=curve[k-1][0] && curve[k][1]>=curve[k-1][1]);
    }
    const err=Math.abs(integralAt(curve,m.elapsed)-expected.get(name));
    assert(err<1e-6,section+"/"+name+" integrated jerk error "+err);
    maxIntegral=Math.max(maxIntegral,err);
    const lines=gunzipSync(fs.readFileSync(path.join(trial,"cmd.csv.gz"))).toString().trim().split("\n");
    assert.equal(lines[0].trim().split(",").pop(),"traj_id");
    for (let i=1;i<lines.length;i++) {
      const row=lines[i].split(",");
      const s=specs[Number(row[row.length-1])-1];
      const p=splinePoint(s,Number(row[0]));
      const delta=Math.hypot(p[0]-row[1],p[1]-row[2],p[2]-row[3]);
      assert(delta<1e-6,section+"/"+name+" #"+i+" error "+delta);
      max=Math.max(max,delta);
      ++commands;
    }
    ++runs;
  }
}
assert(runs>0 && commands>runs);
console.log("B-spline sample check",{runs,commands,max_position_error_m:max,max_integral_error:maxIntegral});
