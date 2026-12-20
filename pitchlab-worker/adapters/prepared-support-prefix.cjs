'use strict';
// Fixed bilateral contact, actual previous load and PVA. Prepared geometry
// only; per-tick weighted pressure hull and every current dynamic constraint
// still use the same public solver. No private game or empirical material.
const {solve,verify,prepareGeometry,geometryWork}=require('./capture-clip-box.cjs');
const {geometry,make:baseFixtures,normalInputs}=require('./normal-capture-existence.cjs');
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const count=()=>({fullSteps:0,rows:0,vertices:0,corners:0,projects:0,guardErrors:0,...geometryWork()});
const proxy=w=>w.rows+w.vertices+w.corners+w.projects+w.sort+w.cross+w.dot+w.lengths+w.equals;
function actual(f,plan,w,token){
 let state={...f,p:f.p.slice(),v:f.v.slice()},trace=[];
 for(let t=0;t<plan.normal.length;t++){
  const req=state.p.map((x,j)=>Math.max(-8,Math.min(8,(plan.target[j]-x)*8-state.v[j]*3.5)));
  const N=plan.normal[t],s={...state,request:req},k=normalInputs(s,N);
  if(!k||k.blocked)return {trace,full:false,reason:k?.blocked??'unsupported'};
  const input={...s,N:k.N,lo:k.lo,hi:k.hi,cap:k.cap,wanted:k.wanted};
  // Optional deliberate support-geometry edits are applied before solve;
  // a stale prepared geometry token must never serve those edits.
  if(plan.edit&&t===plan.edit.tick)input.feet=plan.edit.feet.map(P=>P.map(p=>p.slice()));
  const r=solve(input,1,false,token,w);w.fullSteps++;w.rows+=2*f.feet[0].length*f.feet[1].length;
  w.vertices+=r.w.vertexEvals;w.corners+=r.w.cornerChecks;w.projects+=r.w.projectionChecks;
  if(r.result.state!=='witness')return {trace,full:false,reason:r.result.reason};
  const {force,cop,share}=r.result,chk=verify(input,r.result,token,w),load=[N*share,N*(1-share)];
  const az=N/s.m-s.g+s.dz/s.m,z=s.z+s.zv*s.dt+.5*az*s.dt*s.dt,zv=s.zv+az*s.dt;
  const guarded=chk.ok&&Math.abs(load[0]+load[1]-N)<=1e-7&&Math.abs(share-s.share)<=s.shareRate*s.dt+1e-9&&load.every((x,j)=>x>=-1e-8&&x<=s.loadCaps[j]+1e-7)&&z>=s.zLo&&z<=s.zHi&&Math.abs(zv)<=s.vzCap&&Math.abs(z-k.zNext)<=1e-12&&Math.abs(zv-k.vzNext)<=1e-12;
  if(!guarded){w.guardErrors++;return {trace,full:false,reason:'physical-guard'};}
  const a=force.map((F,j)=>(F+s.drag[j])/s.m),p=s.p.map((x,j)=>x+s.v[j]*s.dt+.5*a[j]*s.dt**2),v=s.v.map((x,j)=>x+a[j]*s.dt);
  state={...s,feet:input.feet,p,v,z,zv,share};
  trace.push({p,v,z,zv,share,force,cop,vertices:r.result.vertices,guard:chk});
 }
 return {trace,full:true,reason:null};
}
function run(f,plans,mode,measure=true){
 const w=count(),token=mode?prepareGeometry(f.feet,w):null,results=[];
 for(const plan of plans)results.push(actual(f,plan,w,token));
 const selected=results.reduce((best,r,i)=>(r.trace.length>0&&(best===null||r.trace.length>results[best].trace.length))?i:best,null);
 return {w,results,selected};
}
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function make(rec){
 const r=rng(rec.seed^0x72935654);
 return baseFixtures(rec).map((old,i)=>{
  const G=geometry(old),face=G[(i+rec.index)%G.length],type=(i+rec.index)%8,dt=rec.family?[1/480,.0035,.006][i%3]:[1/480,.004,.005][i%3];
  const f={...old,dt,zHi:1.8,zLo:.35,vzCap:1.9,shareRate:.7+r()*1.4,zv:(r()-.5)*.25,loadCaps:[old.m*old.g*(.8+r()*.8),old.m*old.g*(.8+r()*.8)]};
  if(type!==7){
   f.share=type%2===0?.06+.07*r():.87+.07*r();
   const cp=face.b-f.margin-[.0002,.0015,.004,.008,.013,.024,.032][(i+Math.floor(i/8))%7],pv=(cp-dot(face.n,f.p))/Math.sqrt(f.z/f.g),vt=type===5?(r()-.5)*.2:0;
   f.v=face.n.map((v,k)=>v*pv+(k===0?-face.n[1]:face.n[0])*vt);
  }
  const horizon=type%2===0?24:8,center=f.feet.flat().reduce((v,x,_,a)=>v.map((u,k)=>u+x[k]/a.length),[0,0]);
  const c=f.feet.map(P=>P.reduce((v,x)=>v.map((u,k)=>u+x[k]/P.length),[0,0])),loaded=center.map((_,k)=>f.share*c[0][k]+(1-f.share)*c[1][k]);
  const bias=(r()-.5)*.9,accels=[0,3.7,-3.8,6.2,-6.5].map(x=>x+bias);
  const plans=accels.map((a,j)=>({normal:Array.from({length:horizon},(_,k)=>f.m*(f.g+a+(j===0?0:.35*a*Math.sin(k/(horizon-1)*Math.PI)))-f.dz),target:j%2===0?loaded:center}));
  if(type===7&&i%5===0)plans.push({normal:Array(horizon).fill(0),target:center});
  // Synthetic support-geometry invalidation faults on selected rows.
  // This is a geometry-authority check, not a physical foot relocation.
  if(type===3){const feet=f.feet.map(P=>P.map(x=>x.slice()));feet[1][0][0]+=.003;plans[0].edit={tick:2,feet};}
  if(type===5){plans[2].edit={tick:1,feet:[f.feet[1],f.feet[0]]};}
  return {f,plans};
 });
}
function same(a,b){if(Object.is(a,b))return true;if(!a||!b||typeof a!=='object'||typeof b!=='object'||Array.isArray(a)!==Array.isArray(b))return false;const k=Object.keys(a),l=Object.keys(b);return k.length===l.length&&k.every((x,i)=>x===l[i]&&same(a[x],b[x]));}
function evaluate(profile,fixture){
 if(![0,1].includes(profile.mode))return {ok:false,loss:1};
 const rows=make(fixture),a=count(),b=count();let mismatch=0,falsePass=0,falseReject=0,selectionMismatch=0,exists=0,partial=0,unresolved=0,plans=0,ticks=0;
 for(const row of rows){
  plans+=row.plans.length;const base=run(row.f,row.plans,0),cand=profile.mode===0?base:run(row.f,row.plans,1);
  mismatch+=+!same(base.results,cand.results);selectionMismatch+=+(base.selected!==cand.selected);
  for(let i=0;i<row.plans.length;i++){
   falsePass+=+(!base.results[i].full&&cand.results[i].full);falseReject+=+(base.results[i].full&&!cand.results[i].full);ticks+=cand.results[i].trace.length;
  }
  for(const key of Object.keys(a)){a[key]+=base.w[key];b[key]+=cand.w[key];}
  if(cand.results.some(x=>x.full))exists++;else if(cand.selected!==null)partial++;else unresolved++;
 }
 const referenceWork=proxy(a),candidateWork=proxy(b);
 return {ok:!mismatch&&!selectionMismatch&&!falsePass&&!falseReject&&!a.guardErrors&&!b.guardErrors&&referenceWork>0,loss:referenceWork?candidateWork/referenceWork:1,views:rows.length,plans,ticks,mismatch,selectionMismatch,falsePass,falseReject,exists,partial,unresolved,referenceWork,candidateWork,baseSteps:a.fullSteps,baseSort:a.sort,baseCross:a.cross,baseDot:a.dot,baseLengths:a.lengths,...b};
}
module.exports={make,run,evaluate,actual,same,proxy,count};
