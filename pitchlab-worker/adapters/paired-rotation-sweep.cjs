'use strict';
// Two synthetic spherical ends on coaxial moving arms. All lengths metres;
// angles radians per normalized tick. No game geometry or athlete data.
function geometry(f) {
  const {r1,r2,w1,w2,nearest,vz,radii}=f;
  if (![r1,r2,w1,w2,nearest,vz,radii].every(Number.isFinite) ||
    r1<=0 || r2<=0 || radii<=0 || nearest<=0 || nearest>=1 ||
    Math.abs(w1)>Math.PI || Math.abs(w2)>Math.PI) throw RangeError('fixture');
  const dw=w1-w2;
  const distance=u=>Math.hypot(r1-r2,2*Math.sqrt(r1*r2)*Math.sin(dw*(u-nearest)/2),vz*(u-nearest))-radii;
  // At nearest both varying terms vanish, so this is the exact min.
  return {distance,exact:Math.abs(r1-r2)-radii,dw};
}
function evaluate({depth,mode},f) {
  if(!Number.isInteger(depth)||depth<0||depth>14||![0,1,2].includes(mode))throw RangeError('profile');
  const {distance,exact,dw}=geometry(f);
  let calls=0;
  const motion=h=>{
    if(mode===0)return (f.r1*Math.abs(f.w1)+f.r2*Math.abs(f.w2)+Math.abs(f.vz))*h;
    // Distance is invariant under rotation in a shared frame. In the
    // smaller arm's moving frame choose the other frame instead, so
    // only the smaller arm sweeps. The axial motion is orthogonal.
    const r=Math.min(f.r1,f.r2),a=Math.abs(dw)*h;
    return mode===1?Math.hypot(r*a,f.vz*h):
      Math.hypot(2*r*Math.sin(a/2),f.vz*h);
  };
  function check(lo,hi,d) {
    const m=(lo+hi)/2,gap=distance(m);calls++;
    if(gap-motion((hi-lo)/2)>1e-12)return true;
    if(gap<=0||d===depth)return false;
    return check(lo,m,d+1)&&check(m,hi,d+1);
  }
  const accepted=check(0,1,0);
  return {ok:!accepted||exact>0,loss:Number(!accepted&&exact>0)+calls/100000,
    exact,accepted,calls};
}
module.exports={evaluate,geometry};
