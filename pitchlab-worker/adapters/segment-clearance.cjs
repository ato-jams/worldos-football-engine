'use strict';
// Standalone artificial continuous 2D point/disk sweeps, no game source or empirical samples.
// Circle/line distance is analytic; conservative Lipschitz certificates must never
// declare an unsafe analytic case safe. Work metric counts distance evaluations.
const tau=2*Math.PI;
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const norm=a=>Math.hypot(...a);
function geometry(f) {
  if(f.kind==='line'){
    const {start:a,delta:d,obstacle:c}=f;
    const s=[a[0]-c[0],a[1]-c[1]],den=dot(d,d);
    const u=den?Math.max(0,Math.min(1,-dot(s,d)/den)):0;
    return {gap:t=>norm([s[0]+d[0]*t,s[1]+d[1]*t])-f.radius,L:norm(d),
      real:norm([s[0]+u*d[0],s[1]+u*d[1]])-f.radius};
  }
  const {r,angle,turn,obstacle:c}=f,phi=Math.atan2(c[1],c[0]),distance=norm(c);
  const lo=Math.min(angle,angle+turn),hi=Math.max(angle,angle+turn);
  const includes=Math.ceil((lo-phi)/tau)<=Math.floor((hi-phi)/tau);
  const gap=t=>norm([r*Math.cos(angle+turn*t)-c[0],r*Math.sin(angle+turn*t)-c[1]])-f.radius;
  return {gap,L:r*Math.abs(turn),real:includes?Math.abs(r-distance)-f.radius:Math.min(gap(0),gap(1))};
}
function certify(profile,f){
  const g=geometry(f),margin=f.margin,eps=1e-12;
  let calls=0,depthMax=0;
  const get=t=>{calls++;return g.gap(t)};
  function rec(lo,hi,a,b,depth){
    depthMax=Math.max(depthMax,depth);
    const w=hi-lo;
    if((profile.endpoints||profile.adaptive) && Math.min(a,b)<=margin) return false;
    if((profile.endpoints||profile.adaptive) && (a+b-g.L*w)*.5-eps>=margin) return true;
    const m=(lo+hi)*.5,z=get(m);
    if(z-g.L*w*.5-eps>=margin) return true;
    if(z<=margin||depth===18)return false;
    return rec(lo,m,a,z,depth+1)&&rec(m,hi,z,b,depth+1);
  }
  function adaptive(lo,hi,a,b,depth){
    depthMax=Math.max(depthMax,depth);
    const w=hi-lo,m=(lo+hi)*.5,z=get(m);
    if(z-g.L*w*.5-eps>=margin)return true;
    if(z<=margin||depth===18)return false;
    a??=get(lo);b??=get(hi);
    if(Math.min(a,b)<=margin)return false;
    if((a+b-g.L*w)*.5-eps>=margin)return true;
    return rec(lo,m,a,z,depth+1)&&rec(m,hi,z,b,depth+1);
  }
  const safe=profile.adaptive?adaptive(0,1,null,null,0):profile.endpoints?rec(0,1,get(0),get(1),0):rec(0,1,null,null,0);
  return {safe,calls,depthMax,real:g.real};
}
function evaluate(profile,f){
  const base=certify({endpoints:false},f),q=certify(profile,f);
  // A candidate may be conservative, but must not reject a previously
  // certifiable safe case or certify an unsafe case.
  const ok=(!q.safe||q.real>=f.margin-1e-10)&&(!base.safe||q.safe);
  return {ok,loss:q.calls,...q,baselineCalls:base.calls,baselineSafe:base.safe};
}
module.exports={evaluate,certify,geometry};
