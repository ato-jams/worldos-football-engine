'use strict';
// Independent synthetic P05/P09 acceleration planning with two exact
// discrete endpoint constraints. No private engine source or observations.
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x));
const smooth=u=>{u=clamp(u,0,1);return u*u*(3-2*u);};
function plan(f,window){
 const {samples,duration,distance,entrySpeed,bump,arm,transferStart,transferEnd,mu,mass}=f;
 if(!Number.isInteger(samples)||samples<30||![duration,distance,entrySpeed,bump,arm,transferStart,transferEnd,mu,mass,window].every(Number.isFinite)||duration<=0||mass<=0||mu<=0||transferEnd<=transferStart||window<0||window>.06)throw new RangeError('invalid fixture or window');
 const n=samples-1,h=duration/n;
 // Baseline quintic speed (derivative of quintic position with fixed initial
 // velocity) plus compact high-curvature disturbance in planned position.
 const x=u=>distance*u**3*(10-15*u+6*u*u)+duration*entrySpeed*(u-6*u**3+8*u**4-3*u**5)+bump*Math.sin(Math.PI*clamp((u-.12)/.18,0,1))**4;
 const v=Array.from({length:samples},(_,i)=>i===0?entrySpeed:i===n?0:(x((i+1)/n)-x((i-1)/n))/(2*h));
 const base=Array.from({length:n},(_,i)=>(v[i+1]-v[i])/h);
 const a=base.slice(),span=Math.round(window/h);
 if(span){
  for(let i=0;i<n;i++){
   let s=0,w=0;
   for(let j=-span;j<=span;j++){const k=i+j;if(k<0||k>=n)continue;const b=span+1-Math.abs(j);s+=b*base[k];w+=b;}
   // Protect smooth endpoint acceleration by blending to baseline there.
   const edge=smooth(Math.min(i,n-1-i)/span);
   a[i]=base[i]+edge*(s/w-base[i]);
  }
  const m=(xs,p)=>xs.reduce((s,x,i)=>s+x*(p===0?1:n-i-.5),0);
  const b0=Array.from({length:n},(_,i)=>{let u=(i+.5)/n;return (u*(1-u))**2;});
  const b1=b0.map((v,i)=>v*(2*(i+.5)/n-1));
  const A=m(b0,0),B=m(b1,0),C=m(b0,1),D=m(b1,1);
  const q=m(base,0)-m(a,0),r=m(base,1)-m(a,1),det=A*D-B*C;
  const k0=(q*D-B*r)/det,k1=(A*r-q*C)/det;
  for(let i=0;i<n;i++)a[i]+=k0*b0[i]+k1*b1[i];
 }
 let velocity=entrySpeed,position=0,minimum=velocity,drive=0,brake=0,yawPeak=0,yawEnergy=0,slew=0,friction=0;
 let prior=0;
 for(let i=0;i<n;i++){
  const u=(i+.5)/n,force=mass*a[i],next=velocity+a[i]*h;
  position+=(velocity+next)*h/2;velocity=next;minimum=Math.min(minimum,velocity);
  drive=Math.max(drive,force);brake=Math.max(brake,-force);
  const yaw=arm*(1-smooth((u-transferStart)/(transferEnd-transferStart)))*force;
  yawPeak=Math.max(yawPeak,Math.abs(yaw));yawEnergy+=yaw*yaw;
  slew=Math.max(slew,Math.abs(force-prior)/h);prior=force;
  friction=Math.max(friction,Math.abs(a[i])/9.81);
 }
 slew=Math.max(slew,Math.abs(prior)/h);
 return {ok:[position,velocity,drive,brake,yawPeak,yawEnergy,slew,friction].every(Number.isFinite)&&minimum>=-1e-8&&friction<=mu+1e-9,position,velocity,minimum,drive,brake,yawPeak,yawRms:Math.sqrt(yawEnergy/n),slew,friction,endpointError:Math.abs(position-distance)};
}
function evaluate(p,f){
 const b=plan(f,0),a=plan(f,p.window);
 return {...a,ok:a.ok&&b.ok&&Math.abs(a.position-b.position)<1e-9&&Math.abs(a.velocity-b.velocity)<1e-9&&['drive','brake','yawPeak','yawRms','friction'].every(k=>a[k]<=b[k]+1e-8),loss:a.slew};
}
module.exports={plan,evaluate};
