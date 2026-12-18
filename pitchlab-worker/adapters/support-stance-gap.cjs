'use strict';
const clamp=(x)=>Math.min(1,Math.max(0,x));
function evaluate(profile,fixture){
 const {span,gapBase,gapGrowth,lateral,forward,lever,brake}=fixture;
 const {width,window,bias}=profile;
 const n=span, dt=1/480;
 const points=[],gaps=[];
 for(let k=0;k<=n;k++){
  const t=k/n;
  const u=clamp((k-(n-window))/Math.max(1,window));
  const q=u**3*(10-15*u+6*u*u);
  const shift=width*(q+bias*u**3*(1-u)**3*(1-2*u));
  points.push([forward*(2*t-t*t),lateral*(1-t)**2-shift,.045*(1-t)**3]);
  gaps.push(gapBase+gapGrowth*(t-.62)**2-shift);
 }
 const norms=[];
 let values=points;
 for(let order=1;order<=3;order++){
  values=values.slice(1).map((p,i)=>p.map((x,j)=>(x-values[i][j])/dt));
  norms.push(Math.max(...values.map(x=>Math.hypot(...x))));
 }
 const clearance=Math.min(...gaps);
 const yaw=Math.abs((lever-width)*brake);
 const ok=Number.isFinite(yaw)&&n>=window&&clearance>=.001&&
   norms[0]<=fixture.speed&&norms[1]<=fixture.accel&&norms[2]<=fixture.jerk;
 return {ok,loss:yaw,clearance,peakSpeed:norms[0],peakAcceleration:norms[1],peakJerk:norms[2]};
}
module.exports={evaluate};
