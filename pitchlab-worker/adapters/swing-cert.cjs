'use strict';
// Pure synthetic 3-D proxy geometry. Units m,s. Not an anatomical model.
const EPS=1e-9, finite=Number.isFinite;
const vec=v=>Array.isArray(v)&&v.length===3&&v.every(x=>finite(x)&&Math.abs(x)<=100);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const mul=(a,k)=>a.map(x=>x*k);
const norm2=a=>a.reduce((s,x)=>s+x*x,0);
const lerp=(a,b,u=.5)=>add(mul(a,1-u),mul(b,u));
function derivative(c,T){
 return c.slice(1).map((x,i)=>mul(sub(x,c[i]),(c.length-1)/T));
}
function split(c){
 const left=[],right=[];
 let row=c;
 while(row.length){
  left.push(row[0]);right.unshift(row[row.length-1]);
  row=row.slice(1).map((x,i)=>lerp(row[i],x));
 }
 return [left,right];
}
function value(c,u){
 let r=c;while(r.length>1)r=r.slice(1).map((x,i)=>lerp(r[i],x,u));return r[0];
}
function valid(f){
 return f&&['p0','v0','a0','p1','v1','a1','hip0','hipV'].every(k=>vec(f[k]))&&
 ['speed','acc','jerk','reach'].every(k=>finite(f[k])&&f[k]>=1e-6&&f[k]<=1e6)&&finite(f.floor)&&Math.abs(f.floor)<=100&&
 Array.isArray(f.T)&&f.T.length>0&&f.T.length<=32&&
 f.T.every((t,i)=>finite(t)&&t>=.05&&t<=4&&(i===0||t>f.T[i-1]));
}
function localControls(f,T){
 const {p0,v0,a0,p1,v1,a1,hip0,hipV}=f,dp=sub(p1,p0);
 // Local origin avoids catastrophic loss of derivatives when global coordinates
 // are large compared with motion over a short interval.
 const p=[
  [0,0,0],mul(v0,T/5),add(mul(v0,2*T/5),mul(a0,T*T/20)),
  add(sub(dp,mul(v1,2*T/5)),mul(a1,T*T/20)),sub(dp,mul(v1,T/5)),dp
 ];
 // Direct derivative endpoint formulas avoid subtracting near-coincident
 // endpoint controls to reconstruct a known velocity or acceleration.
 const v=[v0,add(v0,mul(a0,T/4)),
  add(sub(mul(dp,5/T),mul(add(v0,v1),2)),mul(sub(a1,a0),T/4)),
  sub(v1,mul(a1,T/4)),v1
 ];
 const a=[a0,mul(sub(v[2],v[1]),4/T),mul(sub(v[3],v[2]),4/T),a1];
 const j=derivative(a,T),hipLocal=sub(hip0,p0);
 const r=p.map((x,i)=>sub(x,add(hipLocal,mul(hipV,i*T/5))));
 // Roundoff allowance scales with coordinate/control magnitudes and derivative
 // amplification. It is conservative engineering margin, not formal interval arithmetic.
 const scale=Math.max(1e-12,...[dp,mul(v0,T),mul(v1,T),mul(a0,T*T),mul(a1,T*T)].flat().map(Math.abs));
 const coordScale=Math.max(1,...[p0,p1,hip0,mul(hipV,T)].flat().map(Math.abs));
 const roundoff=128*Number.EPSILON;
 return {cs:[p,v,a,j,r],floorLocal:f.floor-p0[2],
  error:[5*roundoff*scale/T,20*roundoff*scale/T**2,60*roundoff*scale/T**3,roundoff*(coordScale+scale)],
  floorError:roundoff*(coordScale+scale)};
}
function controls(f,T){
 const {cs}=localControls(f,T);
 // Return positions in the conventional world frame for evaluation, but retain
 // the numerically local derivative and reach curves.
 return [cs[0].map(x=>add(x,f.p0)),...cs.slice(1)];
}
// Each Bezier curve is a convex combination of its control vectors.
// Certifying every vector by a convex region proves the entire interval.
// Only a real endpoint witness can reject; imprecise near-limit results remain unknown.
function inspect(curves,f,m,local){
 ++m.boundNodes;
 const [p,...others]=curves,caps=[f.speed,f.acc,f.jerk,f.reach];
 let safe=true,violation=false;
 for(let i=0;i<p.length;i++){
  const z=p[i][2]-local.floorLocal,margin=EPS+local.floorError;
  ++m.vectorChecks;
  if(z<margin)safe=false;
  if((i===0||i===p.length-1)&&z< -margin) violation=true;
 }
 others.forEach((c,k)=>{
  const margin=EPS*Math.max(1,caps[k])+local.error[k];
  const lower=Math.max(0,caps[k]-margin),upper=caps[k]+margin;
  for(let i=0;i<c.length;i++){
   const n=norm2(c[i]);++m.vectorChecks;
   if(margin>=caps[k]||n>lower*lower)safe=false;
   if((i===0||i===c.length-1)&&n>upper*upper) violation=true;
  }
 });
 if(violation)return 'witness';
 return safe?'certified':'unknown';
}
function certify(f,T,startDepth,maxDepth=6){
 if(!valid(f)||!finite(T)||T<.05||T>4||!Number.isInteger(maxDepth)||maxDepth<0||maxDepth>6||!Number.isInteger(startDepth)||startDepth<0||startDepth>maxDepth)throw new RangeError('invalid certification domain');
 const local=localControls(f,T);
 const m={boundNodes:0,splitNodes:0,vectorChecks:0,vectorMidpoints:0};
 function walk(cs,depth){
  if(depth>=startDepth){
   const verdict=inspect(cs,f,m,local);
   if(verdict!=='unknown'||depth===maxDepth)return verdict;
  }
  ++m.splitNodes;
  const pairs=cs.map(c=>{
   m.vectorMidpoints+=c.length*(c.length-1)/2;
   return split(c);
  });
  const left=walk(pairs.map(x=>x[0]),depth+1);
  if(left==='witness')return left;
  const right=walk(pairs.map(x=>x[1]),depth+1);
  if(right==='witness')return right;
  return left==='certified'&&right==='certified'?'certified':'unknown';
 }
 const verdict=walk(local.cs,0);
 return {T,verdict,...m,cost:m.vectorChecks+m.vectorMidpoints};
}
function evaluate(profile,f){
 const d=profile.firstDepth;
 if(!valid(f)||!Number.isInteger(d)||d<0||d>6)return {ok:false,loss:1e9,error:'invalid input'};
 const rows=f.T.map(t=>certify(f,t,d));
 const oracle=f.T.map(t=>certify(f,t,6));
 const same=rows.every((x,i)=>x.verdict===oracle[i].verdict);
 // Conservative workload loss: one vector/margin check or vector midpoint = one counted term.
 // Oracle work is guard overhead, not deployed planner work; reported separately.
 // No label/technique, achieved full-body contact, or probability claimed.
 return {
  ok:same,
  loss:rows.reduce((s,r)=>s+r.cost,0),
  oracleCost:oracle.reduce((s,r)=>s+r.cost,0),
  firstCertifiedT:rows.find(r=>r.verdict==='certified')?.T??null,
  certified:rows.filter(r=>r.verdict==='certified').length,
  witness:rows.filter(r=>r.verdict==='witness').length,
  unknown:rows.filter(r=>r.verdict==='unknown').length,
  rows
 };
}
module.exports={evaluate,controls,value,certify};
