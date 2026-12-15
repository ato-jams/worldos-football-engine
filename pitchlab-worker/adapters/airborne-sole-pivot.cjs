'use strict';
// Independent 2D rigid rectangle swinging above a plane. Synthetic
// dimensions and motion, not a copy of the private engine or observations.
const norm=a=>Math.hypot(...a), sub=(a,b)=>a.map((x,i)=>x-b[i]),hz=480;
function evaluate(profile,f){
 const {n,travel,lift,amplitude,back,front,ankle}=f;
 const maxEnd=Math.max(front,back);
 function run(mode){
  const P=Array.from({length:n+1},(_,k)=>{
   const t=k/n,e=t*t*t*(10+t*(-15+6*t)),arc=Math.sin(Math.PI*t)**2;
   const scale=mode===2?Math.min(1,.93*lift/(amplitude*maxEnd)):1;
   const angle=amplitude*scale*arc*Math.sin(2*Math.PI*t),cs=Math.cos(angle),sn=Math.sin(angle);
   const pivot=mode===0?(angle>=0?-back:front):0;
   const liftUsed=mode===3?Math.max(lift,amplitude*maxEnd/.93):lift;
   const origin=[travel*e+pivot*(1-cs),liftUsed*arc-pivot*sn];
   return [[origin[0]-ankle*sn,origin[1]+ankle*cs],[origin[0]-back*cs,origin[1]-back*sn],[origin[0]+front*cs,origin[1]+front*sn]];
  });
  let peak=0,speed=0,energy=0,jerk=0,floor=0,rigid=0;
  for(let j=0;j<3;j++){
   let v=[0,0],a=[0,0];
   for(let k=1;k<=n+1;k++){
    const nv=k<=n?sub(P[k][j],P[k-1][j]).map(x=>x*hz):[0,0];
    const na=sub(nv,v).map(x=>x*hz);
    peak=Math.max(peak,norm(na));speed=Math.max(speed,norm(nv));energy+=norm(na)**2;jerk+=norm(sub(na,a))**2;
    if(k<=n&&j!==0)floor=Math.min(floor,P[k][j][1]);
    if(k<=n)rigid=Math.max(rigid,Math.abs(norm(sub(P[k][1],P[k][2]))-(front+back)));
    v=nv;a=na;
   }
  }
  return {peak,speed,energy,jerk,floor,rigid,P};
 }
 const before=run(0),after=run(profile.mode);
 const fixed=JSON.stringify(before.P[0])===JSON.stringify(after.P[0])&&before.P[n].every((p,j)=>norm(sub(p,after.P[n][j]))<1e-10);
 delete after.P;
 return {ok:fixed&&after.floor>=-1e-10&&after.rigid<=1e-10&&after.speed<=before.speed+1e-10&&after.energy<=before.energy&&after.jerk<=before.jerk,loss:after.peak,...after,fixed};
}
module.exports={evaluate};
