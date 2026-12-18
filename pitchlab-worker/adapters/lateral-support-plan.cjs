'use strict';
// Independent synthetic two-axis terminal motion. Fixed endpoints,
// nominal support torque only; no measured force or private source.
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x));
const smooth=u=>{u=clamp(u,0,1);return u*u*(3-2*u)};
const choose=(n,k)=>{let c=1;for(let i=1;i<=k;i++)c=c*(n+1-i)/i;return c;};
function model(f,coeff){
 const {duration,steps,mass,mu,distance,entrySpeed,lateral,entryLateral,plantX,plantY,transfer,overlap}=f;
 if(!Number.isInteger(steps)||steps<40||![duration,mass,mu,distance,entrySpeed,lateral,entryLateral,plantX,plantY,transfer,overlap,...coeff].every(Number.isFinite)||duration<=0||mass<=0||mu<=0||overlap<=0||transfer<0||transfer+overlap>1)throw new RangeError('fixture');
 const h=duration/steps,quint=u=>u**3*(10-15*u+6*u*u),initial=u=>u-6*u**3+8*u**4-3*u**5;
 const x=u=>distance*quint(u)+duration*entrySpeed*initial(u);
 const y=u=>lateral*quint(u)+duration*entryLateral*initial(u)+coeff.reduce((sum,c,i)=>sum+c*choose(11,i+3)*u**(i+3)*(1-u)**(8-i),0);
 const pos=Array.from({length:steps+1},(_,i)=>[x(i/steps),y(i/steps)]);
 const speed=pos.map((q,i)=>i===0?[entrySpeed,entryLateral]:i===steps?[0,0]:q.map((_,j)=>(pos[i+1][j]-pos[i-1][j])/(2*h)));
 let peak=0,sq=0,lateralSpeed=0,lateralForce=0,friction=0,minimum=Infinity,offset=0,forceX=0;
 for(let i=0;i<steps;i++){
  const u=(i+.5)/steps,px=(pos[i][0]+pos[i+1][0])/2,py=(pos[i][1]+pos[i+1][1])/2;
  const fx=mass*(speed[i+1][0]-speed[i][0])/h,fy=mass*(speed[i+1][1]-speed[i][1])/h;
  // Opposite foot joins gradually; use prescribed vertical load shares
  // only for the nominal moment, no measured CoP or angular momentum.
  const share=.5*smooth((u-transfer)/overlap),cx=plantX+share*.18,cy=plantY*(1-2*share);
  const yaw=(cx-px)*fy-(cy-py)*fx;
  peak=Math.max(peak,Math.abs(yaw));sq+=yaw*yaw;lateralSpeed=Math.max(lateralSpeed,Math.abs(speed[i][1]),Math.abs(speed[i+1][1]));lateralForce=Math.max(lateralForce,Math.abs(fy));
  friction=Math.max(friction,Math.hypot(fx,fy)/(mass*9.81));minimum=Math.min(minimum,speed[i][0],speed[i+1][0]);forceX=Math.max(forceX,Math.abs(fx));
  offset=Math.max(offset,Math.abs(py-(lateral*quint(u)+duration*entryLateral*initial(u))));
 }
 const rms=Math.sqrt(sq/steps);
 const endpoint=Math.max(Math.abs(pos[steps][0]-distance),Math.abs(pos[steps][1]-lateral),Math.hypot(...speed[steps]));
 return {ok:[peak,rms,lateralSpeed,lateralForce,friction,minimum,offset,forceX,endpoint].every(Number.isFinite)&&minimum>=-1e-8&&friction<=mu+1e-9&&offset<=.02&&endpoint<1e-8,peak,rms,lateralSpeed,lateralForce,friction,minimum,offset,forceX,endpoint,loss:peak};
}
function evaluate(profile,f){
 const step=profile.step;
 if(!Number.isFinite(step)||step<0||step>.012)throw new RangeError('step');
 const base=model(f,Array(6).fill(0));let best=base,c=Array(6).fill(0);
 const legal=a=>a.ok&&['peak','rms','lateralSpeed','lateralForce','friction','forceX','endpoint'].every(k=>a[k]<=base[k]+1e-9);
 // Deterministic bounded coordinate projection, with the original
 // per-case lateral force, lateral speed and traction peaks protected.
 if(step)for(let pass=0;pass<6;pass++){
  const increment=step/(1+pass);
  for(let i=0;i<c.length;i++)for(const sign of [-1,1]){
   const trial=c.slice();trial[i]+=sign*increment;
   const a=model(f,trial);
   if(legal(a)&&a.peak<best.peak-1e-7&&a.rms<=best.rms+1e-9){best=a;c=trial;}
  }
  // smaller next step can find a feasible solution, so do not unboundedly retry
 }
 return {...best,ok:base.ok&&legal(best),coefficients:c};
}
module.exports={model,evaluate};
