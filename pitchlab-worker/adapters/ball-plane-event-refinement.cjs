'use strict';
// Independent, artificial ground-ball/plane numerical study using only the already-public ball solver.
// No controller, learned weight, shoe geometry, private calibration, engine source, or human observation.
const B=require('../ball-core.cjs');
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
function rng(seed){let s=seed>>>0;return()=>((s=(Math.imul(s,1664525)+1013904223)>>>0)/4294967296);}
function fixtures(f){
 if(!Number.isSafeInteger(f.seed)||!Number.isInteger(f.count)||f.count<1||f.count>8192||![0,1].includes(f.family))throw Error('fixture domain');
 const r=rng(f.seed),range=(a,b)=>a+(b-a)*r(),out=[];
 for(let i=0;i<f.count;i++){
  const dt=[1/960,1/480,1/240][i%3],c=B.turfConfig({dt}),x=range(-1,1),speed=f.family===1?range(.4,27):range(1,22);
  const s=B.state([x,range(-1,1),c.r],[speed,range(-2,2),0],[range(-30,30),range(f.family===1?-120:-80,f.family===1?160:120),range(-30,30)]);
  const end=B.step(s,c,dt);
  const u=i%8===0?-.1:i%8===1?1.1:i%8===2?0:i%8===3?1:range(.02,.98);
  const plane=x+u*(end.p[0]-x);
  out.push({s,c,plane,dt,end});
 }
 return out;
}
// Oracle: exact public step at trial fraction and independent uniform monotonicity witnesses.
// This checks the numerical contract of this ground-ball scope, not continuous real-world collision.
function oracle(f){
 const {s,c,plane,dt,end}=f;let prev=s.p[0];
 for(let i=1;i<=8;i++){const b=B.step(s,c,dt*i/8);if(!Number.isFinite(b.p[0])||b.p[0]<prev-1e-12||b.v[0]<=0||Math.abs(b.p[2]-c.r)>1e-7)return {scope:false};prev=b.p[0];}
 if(plane<s.p[0]||plane>end.p[0])return {scope:true,hit:false};
 let l=0,h=1;for(let i=0;i<36;i++){const m=(l+h)/2,p=B.step(s,c,dt*m).p[0];if(p<plane)l=m;else h=m;}
 return {scope:true,hit:true,u:plane===s.p[0]?0:plane===end.p[0]?1:(l+h)/2};
}
function solve(f,iterations){
 const {s,c,plane,dt,end}=f,x=s.p[0],y=end.p[0];
 if(!Number.isFinite(x+y+plane)||y<x)return {unknown:true,calls:0};
 if(plane<x||plane>y)return {hit:false,calls:0};
 if(plane===x||plane===y)return {hit:true,u:plane===x?0:1,calls:0};
 let lo=0,hi=1,l=x-plane,h=y-plane,u=clip(-l/(h-l),0,1),calls=0;
 // Safeguarded in-bracket secant: start with chord; re-evaluate the actual integrator.
 // The exact consumed time and residual always derive from the same original ball state.
 for(let i=0;i<iterations;i++){
  const p=B.step(s,c,u*dt).p[0]-plane;calls++;
  if(!Number.isFinite(p))return {unknown:true,calls};
  if(Math.abs(p)<=1e-12)break;
  if(p<0){lo=u;l=p}else{hi=u;h=p}
  if(hi-lo<1e-12)break;
  u=clip(lo-l*(hi-lo)/(h-l),lo,hi);
 }
 return {hit:true,u,calls};
}
function evaluate(profile,f){
 if(![0,1,2,3,4].includes(profile.iterations))throw Error('profile domain');
 let total=0,unknown=0,hits=0,falseAccept=0,falseReject=0,invalid=0,calls=0,maxTimeError=0,maxResidual=0,loss=0;
 for(const x of fixtures(f)){
  const o=oracle(x),v=solve(x,profile.iterations);calls+=v.calls;
  if(!o.scope){unknown++;continue;}total++;
  if(v.unknown){invalid++;continue;}
  if(v.hit&&!o.hit){falseAccept++;continue;}if(!v.hit&&o.hit){falseReject++;continue;}if(!o.hit)continue;
  hits++;if(!Number.isFinite(v.u)||v.u<0||v.u>1){invalid++;continue;}
  const b=v.u===0?x.s:B.step(x.s,x.c,x.dt*v.u),err=Math.abs(v.u-o.u)*x.dt,res=Math.abs(b.p[0]-x.plane);
  maxTimeError=Math.max(maxTimeError,err);maxResidual=Math.max(maxResidual,res);
  // Normalized spatial error only. Comparison counts separately expose computation cost.
  loss+=Math.min(1,res/0.00001);
 }
 return {ok:total>0&&hits>0&&falseAccept===0&&falseReject===0&&invalid===0,loss:hits?loss/hits:1,total,hits,unknown,falseAccept,falseReject,invalid,calls,maxTimeError,maxResidual};
}
module.exports={fixtures,oracle,solve,evaluate};
