'use strict';
// Public analytic fixture, not the private engine or measured athlete.
const norm=a=>Math.hypot(...a);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const rate=480;
const ease=u=>u*u*u*(10-15*u+6*u*u);
function evaluate(profile,f) {
 const {samples,dx,dy,lift,skew,obstacle,radius}=f;
 const path=Array.from({length:samples+1},(_,i)=>{
  const u=i/samples, w=u+skew*u*(1-u);
  return [dx*ease(w),dy*ease(w),lift*Math.sin(Math.PI*u)**3];
 });
 function measure(p) {
  let v=[0,0,0],a=[0,0,0],peak=0,energy=0,jerk=0,speed=0,clearance=Infinity;
  for(let i=1;i<=samples+1;i++){
   const v1=i<=samples?sub(p[i],p[i-1]).map(x=>x*rate):[0,0,0];
   const a1=sub(v1,v).map(x=>x*rate);
   peak=Math.max(peak,norm(a1)); energy+=norm(a1)**2;
   jerk+=norm(sub(a1,a))**2; speed=Math.max(speed,norm(v1));
   if(i<=samples) clearance=Math.min(clearance,norm(sub(p[i],obstacle))-radius);
   v=v1;a=a1;
  }
  return {peak,energy,jerk,speed,clearance};
 }
 const base=measure(path);
 let best=base,chosen=path,mode=null;
 let peak=[0,0,0];
 for(let i=1;i<Math.floor(samples*.38);i++){
  const a=path[i].map((x,k)=>path[i+1][k]-2*x+path[i-1][k]);
  if(norm(a)>norm(peak))peak=a;
 }
 const d=profile.axis===1?peak:profile.axis===2?[peak[0],peak[1],0]:[0,0,peak[2]];
 if(profile.axis!==0&&norm(d)>0)for(const fraction of [.55,.70,.85]){
  const end=Math.floor(samples*fraction);
  for(const amplitude of [.001,.003,.006,.010]){
   const trial=path.map((p,j)=>{
    if(j<2||j>=end)return p;
    const u=(j-1)/(end-1), scale=64*u**3*(1-u)**3*amplitude/norm(d);
    return p.map((x,k)=>x-d[k]*scale);
   });
   if(trial.some(p=>p[2]<-1e-12))continue;
   const q=measure(trial);
   if(q.peak<best.peak&&q.energy<=base.energy&&q.jerk<=base.jerk&&q.speed<=base.speed&&q.clearance>=0){
    best=q;chosen=trial;mode={fraction,amplitude};
   }
  }
 }
 const fixed=JSON.stringify(chosen.slice(0,2))===JSON.stringify(path.slice(0,2))&&JSON.stringify(chosen.slice(-3))===JSON.stringify(path.slice(-3));
 return {ok:fixed&&chosen.every(p=>p[2]>=-1e-12)&&best.clearance>=0&&best.energy<=base.energy&&best.jerk<=base.jerk&&best.speed<=base.speed,loss:best.peak,...best,mode,fixed};
}
module.exports={evaluate};
