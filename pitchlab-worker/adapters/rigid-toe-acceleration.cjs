'use strict';

// Independent artificial rigid point, not human observations. SI units.
// Differentiation estimates instantaneous acceleration of a translating
// and rotating point. The analytical reference comes from the same
// synthetic polynomial, not a simulation fitted to measured motion.
const coefficients={
  3:[1,-2,1],
  5:[-1/12,4/3,-5/2,4/3,-1/12],
  7:[1/90,-3/20,3/2,-49/18,3/2,-3/20,1/90]
};
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const scale=(a,k)=>a.map(x=>x*k);
const sub=(a,b)=>add(a,scale(b,-1));
const norm=a=>Math.hypot(...a);
function values(f,t){
 const q=(a)=>a[0]+t*(a[1]+t*(a[2]+t*a[3]));
 const p=f.translation.map(q),theta=q(f.angle);
 const r=[f.radius*Math.cos(theta),f.radius*Math.sin(theta)];
 return {p,r,point:add(p,r)};
}
function exact(f,t){
 const angle=f.angle,omega=angle[1]+2*t*angle[2]+3*t*t*angle[3],
   alpha=2*angle[2]+6*t*angle[3],r=values(f,t).r;
 const translation=f.translation.map(v=>2*v[2]+6*t*v[3]);
 const rotation=add(scale(r,-omega*omega),scale([-r[1],r[0]],alpha));
 return {translation,rotation,point:add(translation,rotation)};
}
function estimate(f,t,h,stencil){
 const w=coefficients[stencil];
 if(!w||!(h>0))throw RangeError('stencil or time step');
 const k=(w.length-1)/2;
 let translation=[0,0],rotation=[0,0],point=[0,0],rigidity=0;
 for(let i=0;i<w.length;i++){
  const v=values(f,t+h*(i-k));
  translation=add(translation,scale(v.p,w[i]/(h*h)));
  rotation=add(rotation,scale(v.r,w[i]/(h*h)));
  point=add(point,scale(v.point,w[i]/(h*h)));
  rigidity=Math.max(rigidity,Math.abs(norm(v.r)-Math.abs(f.radius)));
 }
 return {translation,rotation,point,rigidity,closure:norm(sub(point,add(translation,rotation)))};
}
function evaluate({stencil},f){
 const h=1/f.hz;
 let error=0,peakError=0,closure=0,rigidity=0,refPeak=0,estimatePeak=0;
 for(const t of f.times){
  const a=exact(f,t),b=estimate(f,t,h,stencil);
  const e=norm(sub(a.translation,b.translation))+norm(sub(a.rotation,b.rotation))+norm(sub(a.point,b.point));
  error+=e*e;peakError=Math.max(peakError,e);
  closure=Math.max(closure,b.closure);rigidity=Math.max(rigidity,b.rigidity);
  refPeak=Math.max(refPeak,norm(a.point));estimatePeak=Math.max(estimatePeak,norm(b.point));
 }
 return {ok:[error,peakError,closure,rigidity,refPeak,estimatePeak].every(Number.isFinite)&&closure<1e-7&&rigidity<1e-12,
   loss:Math.sqrt(error/f.times.length),peakError,closure,rigidity,refPeak,estimatePeak};
}
module.exports={evaluate,exact,estimate};
