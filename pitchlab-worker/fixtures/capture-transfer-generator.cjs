'use strict';
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const seedgen=(s)=>()=>((s=(Math.imul(s,1664525)+1013904223)>>>0)/2**32);
function fixtures(seed,prefix){
 const random=seedgen(seed),r=(a,b)=>a+(b-a)*random();
 return Array.from({length:20},(_,i)=>{
  const oldFoot=[r(-2,2),r(-2,2)],angle=r(-3,3),ex=[Math.cos(angle),Math.sin(angle)],ey=[-ex[1],ex[0]];
  const newLocal=[r(.22,.53),r(-.25,.25)];
  const halfPatch=[r(.06,.105),r(.035,.085)],h=r(.72,1.12),w=Math.sqrt(9.81/h);
  let tLand=r(.04,.23),transfer=r(.22,.34),dwell=r(.08,.24),slew=r(1.2,1.85)/transfer;
  let mu=r(.36,.85),jerk=r(35,65);
  // Synthetic goal pressure used only to create a distribution of initial states:
  // diverse centre/offset/early-late goals, outside patch and constrained cases.
  let m=i%5===0?.5:r(.33,.67);
  let offset=i%5===0?[0,0]:[r(-.90,.90)*halfPatch[0],r(-.90,.90)*halfPatch[1]];
  if(i===13||i===18)offset=[1.8*halfPatch[0],1.75*halfPatch[1]];
  const target=add(newLocal,add(mul(ex,offset[0]),mul(ey,offset[1])));
  const zero=[0,0],mid=mul(target,m);
  // Independent analytic inverse of xi'=w(xi-u), rather than calling
  // the candidate's x/v integrator. Affine u has particular xi=u+u'/w.
  const inverse=(end,u0,u1,T)=>{
   const k=mul(sub(u1,u0),1/T/w);
   return add(add(u0,k),mul(sub(sub(end,u1),k),Math.exp(-w*T)));
  };
  const xi0=mul(inverse(inverse(target,mid,target,transfer/2),zero,mid,transfer/2),Math.exp(-w*tLand));
  const initial=[newLocal[0]*r(.12,.35),newLocal[1]*r(.12,.35)+r(-.03,.03)];
  let velocity=mul(sub(xi0,initial),w);
  if(i===15)velocity=add(velocity,[.8,-.4]);
  if(i===16)mu=.11;
  if(i===17)slew=.8/transfer;
  if(i===19)jerk=10.01;
  if(i<17&&i%6===2)velocity=add(velocity,[r(-.04,.04),r(-.04,.04)]);
  const fixture={id:prefix+'-'+String(i+1).padStart(2,'0'),com:add(oldFoot,initial),velocity,oldFoot,newFoot:add(oldFoot,newLocal),heading:angle,halfPatch,h,tLand,transfer,dwell,slew,mu,jerk,captureTol:r(.006,.018),nextSpeed:r(.35,.85),nextRadius:r(.1,.18)};
  // Fixed decimal roundoff in queue independent from solver internal precision.
  return JSON.parse(JSON.stringify(fixture,(k,x)=>typeof x==='number'?Number(x.toFixed(9)):x));
 });
}
const task={id:'synthetic-capture-pressure-transfer',adapter:'adapters/capture-transfer.cjs',
 evidence:'P05/P06/P09 constant-height, zero angular momentum planar LIPM and a finite new-foot pressure patch. Continuous analytic integration through old support, two load-share ramps and a fixed-pressure post-transfer dwell; continuous friction and jerk endpoint guards follow convexity of squared relative state norms. Compare fixed-centre half-time load transfer to finite feasible schedules and pressure endpoints, objective terminal/next capture error while retaining velocity. Failure is explicit (no-plan or uncaptured); finite-horizon readiness is not a proof of indefinite stability, contact or human movement. All constraints and cases are synthetic, independent train and holdout seeds; no protected or measured inputs.',
 baseline:{midSamples:0,patchFraction:0},training:fixtures(20261,'train'),holdout:fixtures(75913,'holdout'),
 candidates:[1,3,5,9].flatMap(midSamples=>[.35,.70,1].map(patchFraction=>({midSamples,patchFraction}))),
 batchSize:12,minImprovement:.005,maxHoldoutRegression:0};
const q={schema:1,tasks:[task]};
if(require.main===module)console.log(JSON.stringify(q,null,2));
module.exports={task};
