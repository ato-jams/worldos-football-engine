'use strict';

const norm = p => Math.hypot(...p);
const diff = (a,b) => a.map((x,i) => x-b[i]);
const rate = 480;

function evaluate(profile, fixture) {
 const { samples, distance, lateral, lift, bend, lead, obstacle, radius } = fixture;
 const start = [0, 0, 0];
 const end = [distance, lateral, lift];
 function sample(j) {
  if (j > samples) return end.map((x,i) => x+lead[i]*(j-samples)/rate);
  const t = j/samples, ease = t*t*(3-2*t);
  const bump = t*t*(1-t)**2;
  return [distance*ease+lead[0]*(t-1)*t*t*samples/rate,
   lateral*ease+bend*bump*16,
   lift*ease + .035*Math.sin(Math.PI*t)**2];
 }
 const original = Array.from({length:samples+3},(_,j)=>j===0?start:sample(j));
 function measure(path) {
  let previous = [0,0,0], priorA = [0,0,0];
  let peak = 0, speed = 0, join = 0, jerk = 0, energy = 0, clearance = Infinity;
  for (let j=1;j<path.length;j++) {
   const v=diff(path[j],path[j-1]), a=diff(v,previous);
   peak=Math.max(peak,norm(a));
   speed=Math.max(speed,norm(v));
   if (j>=samples-1) join=Math.max(join,norm(a));
   energy+=norm(a)**2;
   jerk+=norm(diff(a,priorA))**2;
   if(j<samples)clearance=Math.min(clearance,norm(diff(path[j],obstacle))-radius);
   previous=v;
   priorA=a;
  }
  return { peak, speed, join, energy, jerk, clearance };
 }
 const base=measure(original), anchor=samples-profile.tail;
 let best=base, chosen=original, horizon=null;
 const acceptable=x=>x.clearance>=0 && x.speed<=base.speed+1e-10 &&
  x.join<=base.join+1e-10 && x.peak<=base.peak+1e-10 &&
  x.energy<=base.energy+1e-12 && x.jerk<=base.jerk+1e-12;
 for (const fraction of [.22,.30,.40,.50,.60]) {
  const first=anchor-Math.round(anchor*fraction), n=anchor-first;
  const nodes=[-2,-1,0,n,n+1,n+2];
  const path=original.slice();
  for (let j=first+1;j<anchor;j++) {
   const value=[0,0,0];
   for(let i=0;i<nodes.length;i++) {
    let weight=1;
    for(let k=0;k<nodes.length;k++)if(k!==i)weight*=(j-first-nodes[k])/(nodes[i]-nodes[k]);
    for(let axis=0;axis<3;axis++)value[axis]+=original[first+nodes[i]][axis]*weight;
   }
   path[j]=value;
  }
  if (path.some(p=>p[2]<0))continue;
  const outcome=measure(path);
  if(acceptable(outcome)&&outcome.peak<best.peak-1e-10) {
   best=outcome;
   chosen=path;
   horizon=n;
  }
 }
 return {
  ok:acceptable(best)&&chosen.slice(samples).every((p,j)=>p===original[samples+j]),
  loss:best.peak*rate**2, join:best.join*rate**2, speed:best.speed*rate,
  clearance:best.clearance, horizon, tail:profile.tail
 };
}
module.exports={evaluate};
