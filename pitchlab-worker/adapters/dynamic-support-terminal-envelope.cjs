'use strict';
// Independent artificial directional necessary bound for prescribed,
// time-dependent support and positive normal/height sequences.
// No private geometry, trajectories, or player-specific parameters.
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1],cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
const pair=(a,b,t)=>[t*a[0]+(1-t)*b[0],t*a[1]+(1-t)*b[1]];
const vec=x=>Array.isArray(x)&&x.length===2&&x.every(v=>Number.isFinite(v)&&Math.abs(v)<=12);
function faces(rows){
 const sorted=rows.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
 const chain=ps=>{const h=[];for(const p of ps){while(h.length>=2&&cross(h.at(-2),h.at(-1),p)<=1e-12)h.pop();h.push(p)}return h;};
 const h=chain(sorted).slice(0,-1).concat(chain(sorted.slice().reverse()).slice(0,-1));
 return h.map((a,i)=>{const b=h[(i+1)%h.length],dx=b[0]-a[0],dy=b[1]-a[1],L=Math.hypot(dx,dy);return {n:[dy/L,-dx/L],b:(dy*a[0]-dx*a[1])/L}}).filter(f=>Number.isFinite(f.b));
}
const count=()=>({pairs:0,dots:0,combines:0,propagations:0,fallback:0});
const proxy=w=>6*w.pairs+3*w.dots+3*w.combines+12*w.propagations;
function valid(r){
 if(!r||!vec(r.p)||!vec(r.v)||!Array.isArray(r.steps)||r.steps.length<1||r.steps.length>240||!Array.isArray(r.target)||r.target.length<3||r.target.length>24||!r.target.every(vec)||!Number.isFinite(r.tau)||r.tau<.1||r.tau>1||!(r.margin>=0&&r.margin<=.03))return false;
 let duration=0;
 for(const s of r.steps){
  if(!s||![s.lo,s.hi,s.dt,s.lambda,s.dragBound].every(Number.isFinite)||s.lo<0||s.hi>1||s.lo>s.hi||s.lambda<=0||s.lambda>45||s.dt<.001||s.dt>.02||s.dragBound<0||s.dragBound>4||!Array.isArray(s.parts)||s.parts.length!==2)return false;
  for(const P of s.parts)if(!Array.isArray(P)||P.length<3||P.length>12||!P.every(vec))return false;
  duration+=s.dt;
 }
 return duration<=1;
}
function extrema(s,n,mode,w){
 let lo=Infinity,hi=-Infinity;
 if(!mode){
  for(const t of [s.lo,s.hi])for(const a of s.parts[0])for(const b of s.parts[1]){
   const x=dot(pair(a,b,t),n);w.pairs++;w.dots++;lo=Math.min(lo,x);hi=Math.max(hi,x);
  }
 }else{
  const bounds=s.parts.map(P=>{
   let lo=Infinity,hi=-Infinity;
   for(const a of P){const x=dot(a,n);w.dots++;lo=Math.min(lo,x);hi=Math.max(hi,x);}
   return [lo,hi];
  });
  for(const t of [s.lo,s.hi]){
   const l=t*bounds[0][0]+(1-t)*bounds[1][0],h=t*bounds[0][1]+(1-t)*bounds[1][1];w.combines+=2;lo=Math.min(lo,l);hi=Math.max(hi,h);
  }
 }
 return [lo,hi];
}
// Both x and v have nonnegative transition coefficients; min/max of
// independent support projections and drag can be achieved simultaneously
// in this directional relaxation. Roll forward the same discrete equations.
function directional(r,n,mode,w){
 let a=dot(r.p,n),b=a,v=dot(r.v,n),z=v;w.dots+=2;
 for(const s of r.steps){
  const [l,h]=extrema(s,n,mode,w),dt=s.dt,k=s.lambda,al=k*(a-h)-s.dragBound,ah=k*(b-l)+s.dragBound;
  a+=v*dt+.5*al*dt*dt;b+=z*dt+.5*ah*dt*dt;v+=al*dt;z+=ah*dt;w.propagations+=2;
 }
 return [a,b,a+r.tau*v,b+r.tau*z];
}
// Strict rejection with coordinate/growth-scaled engineering slack. Near
// decision boundaries the optimized path falls back to direct pair evaluation.
const slack=(B,b,m)=>1e-8*(1+Math.abs(b)+m+Math.max(...B.map(Math.abs)));
function decision(B,f,m){const e=slack(B,f.b,m),edge=f.b-m;return [B[0]>edge+e,B[2]>edge+e];}
function run(r,mode){
 const w=count(),F=valid(r)?faces(r.target):[];
 if(F.length<3)return {state:'unknown',reason:'unsupported',bounds:[],reject:[],w};
 const bounds=[],reject=[];
 for(const f of F){
  let B=directional(r,f.n,mode,w);const e=slack(B,f.b,r.margin),edge=f.b-r.margin;
  if(!B.every(Number.isFinite))return {state:'unknown',reason:'overflow',bounds:[],reject:[],w};
  if(mode&&(Math.abs(B[0]-edge)<=4*e||Math.abs(B[2]-edge)<=4*e)){B=directional(r,f.n,0,w);w.fallback++;}
  bounds.push(B);reject.push(decision(B,f,r.margin));
 }
 return {state:reject.some(p=>p.some(Boolean))?'reject-necessary':'not-rejected',reason:null,bounds,reject,w};
}
// Separate direct vector forward integrator; no bound recurrence here.
// Each acceleration is from the sampled CoP and bounded per-step drag.
// A valid trajectory must lie inside every directional interval;
// a terminal COM+capture-inside trajectory may never be rejected.
function sample(r,seed){
 const rand=rng(seed);let p=r.p.slice(),v=r.v.slice();
 for(const s of r.steps){
  const a=s.parts[0][Math.floor(rand()*s.parts[0].length)],b=s.parts[1][Math.floor(rand()*s.parts[1].length)],t=s.lo+(s.hi-s.lo)*rand(),u=pair(a,b,t);
  const q=rand()*2*Math.PI,mag=s.dragBound*rand(),d=[mag*Math.cos(q),mag*Math.sin(q)],acc=p.map((x,j)=>s.lambda*(x-u[j])+d[j]);
  p=p.map((x,j)=>x+v[j]*s.dt+.5*acc[j]*s.dt*s.dt);v=v.map((x,j)=>x+acc[j]*s.dt);
 }
 return {p,v,cp:p.map((x,j)=>x+r.tau*v[j])};
}
function rng(seed){return ()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32)}
function make(rec){
 const r=rng(rec.seed),rows=[];
 // Fresh state geometries, translated/rotated supports; different held-out
 // duration/dt/height/load families. No empirical or private parameters.
 for(let i=0;i<18;i++){
  const ang=r()*Math.PI*2,tx=6*(r()-.5),ty=6*(r()-.5),C=Math.cos(ang),S=Math.sin(ang),R=([x,y])=>[tx+C*x-S*y,ty+S*x+C*y],D=([x,y])=>[C*x-S*y,S*x+C*y];
  const sole=(cx,cy,k,A,B,t)=>Array.from({length:k},(_,j)=>{const a=2*Math.PI*j/k;const x=A*Math.cos(a),y=B*Math.sin(a);return R([cx+x*Math.cos(t)-y*Math.sin(t),cy+x*Math.sin(t)+y*Math.cos(t)])});
  const k=4+(i+rec.index)%5,A=.07+.05*r(),B=.027+.027*r(),old=sole(-.11,.01,k,A,B,.1),hold=sole(.085,-.03,k+1,A,B,-.11);
  const h=rec.family?[.025,.057,.106,.154][i%4]:[.033,.064,.100,.135][i%4],dt=rec.family?[.0025,.00375,.005][(i+rec.index)%3]:1/480,T=Math.max(8,Math.floor(h/dt)),unload=Math.max(1,Math.round(T*.2)),landing=Math.max(unload+1,Math.floor(T*.75)),lambda0=8+12*r(),drag=.002+.03*r();
  const p=R([(r()-.5)*.12,(r()-.5)*.05]),v=D([(r()-.5)*(i%3===0?3:1.6),(r()-.5)*.95]),tau=.22+.16*r();
  for(let j=0;j<4;j++){
   const x=-.33+.17*j+(r()-.5)*.06,y=(r()-.5)*.14,newFoot=sole(x,y,k,A,B,(j-1.5)*.25),steps=[];
   for(let t=0;t<T;t++){
    const before=t<unload,mid=t>=unload&&t<landing,lo=before?Math.max(0,.24*(1-t/unload)-.02):0,hi=before?Math.max(lo,.33*(1-t/unload)):mid?0:Math.min(.36,.05*(t-landing+1));
    steps.push({parts:[t<landing?old:newFoot,hold],lo,hi,dt,lambda:lambda0*(1+.24*Math.sin(t/T*Math.PI*2)),dragBound:drag});
   }
   const row={p,v,steps,target:newFoot.concat(hold),tau,margin:i%4===0?.008:.001};
   // Shift only the terminal support constraint of a few rows to a
   // directional bound, exercising near-threshold fallback (not trajectory).
   if(i%8===0&&j===0){
    const f=faces(row.target)[0],B=directional(row,f.n,0,count()),shift=Math.max(-.5,Math.min(.5,B[2]-(f.b-row.margin)+(i%16===0?0:1e-10)));
    row.target=row.target.map(a=>a.map((x,l)=>x+f.n[l]*shift));
   }
   if(i===17&&j===3)row.steps[0]={...row.steps[0],lo:.8,hi:.1}; // fail closed
   rows.push(row);
  }
 }
 return rows;
}
function evaluate(profile,rec){
 if(![0,1].includes(profile.mode))return {ok:false,loss:1};
 let baseWork=0,candidateWork=0,mismatch=0,falseReject=0,falseUnprune=0,intervalError=0,sampleErrors=0,samplePassing=0,sampleCases=0,rejects=0,unsupported=0,fallback=0,maxError=0,dotCalls=0,propagations=0;
 const rows=make(rec);
 for(let i=0;i<rows.length;i++){
  const r=rows[i],a=run(r,0),b=profile.mode?run(r,1):a;baseWork+=proxy(a.w);candidateWork+=proxy(b.w);fallback+=b.w.fallback;dotCalls+=b.w.dots;propagations+=b.w.propagations;
  mismatch+=+(a.state!==b.state||JSON.stringify(a.reject)!==JSON.stringify(b.reject));
  falseReject+=+(a.state!=='reject-necessary'&&b.state==='reject-necessary');falseUnprune+=+(a.state==='reject-necessary'&&b.state!=='reject-necessary');
  rejects+=+(b.state==='reject-necessary');unsupported+=+(b.state==='unknown');
  if(a.bounds.length!==b.bounds.length){intervalError++;continue;}
  for(let j=0;j<a.bounds.length;j++)for(let k=0;k<4;k++){
   const e=Math.abs(a.bounds[j][k]-b.bounds[j][k]);maxError=Math.max(maxError,e);intervalError+=+(e>1e-8*(1+Math.abs(a.bounds[j][k])));
  }
  if(b.state==='unknown')continue;
  const F=faces(r.target);
  for(let s=0;s<6;s++){
   const u=sample(r,rec.seed^Math.imul(i*6+s+1,2654435761));let pass=true;sampleCases++;
   for(let j=0;j<F.length;j++){
    const f=F[j],x=dot(u.p,f.n),cp=dot(u.cp,f.n),B=b.bounds[j],e=slack(B,f.b,r.margin)*2;
    sampleErrors+=+(x<B[0]-e||x>B[1]+e||cp<B[2]-e||cp>B[3]+e);
    if(x>f.b-r.margin||cp>f.b-r.margin)pass=false;
   }
   if(pass){samplePassing++;sampleErrors+=+(b.state==='reject-necessary')}
  }
 }
 return {ok:!mismatch&&!falseReject&&!falseUnprune&&!intervalError&&!sampleErrors&&baseWork>0,loss:candidateWork/baseWork,rows:rows.length,rejects,unsupported,baseWork,candidateWork,mismatch,falseReject,falseUnprune,intervalError,sampleErrors,samplePassing,sampleCases,maxError,fallback,dotCalls,propagations};
}
module.exports={evaluate,make,run,faces,directional,extrema,count,sample,proxy};
