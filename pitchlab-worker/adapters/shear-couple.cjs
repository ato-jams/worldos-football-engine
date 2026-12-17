'use strict';
// Independent synthetic planar wrench: nominal point contacts with prescribed
// normal loads. A shift of equal and opposite tangential forces changes the
// moment while preserving the net force and normal loads. No human data.
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1],mag=a=>Math.hypot(...a),cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const add=(a,b,s=1)=>a.map((x,i)=>x+s*b[i]),clip=(x,a,b)=>Math.min(b,Math.max(a,x));
function solve({L,R,n,h,mu,center,strength}){
 const total=n[0]+n[1],r=total?n[1]/total:0,base=[h.map(x=>x*(1-r)),h.map(x=>x*r)];
 const arm=add(R,L,-1),span=mag(arm),u=span?[-arm[1]/span,arm[0]/span]:[0,0];
 const moment=f=>cross(add(L,center,-1),f[0])+cross(add(R,center,-1),f[1]);
 let lo=-Infinity,hi=Infinity;
 for(let j=0;j<2;j++){
  const projection=(j===0?-1:1)*dot(base[j],u),disk=(mu*n[j])**2;
  const extent=Math.sqrt(Math.max(0,disk-dot(base[j],base[j])+projection**2));
  lo=Math.max(lo,-projection-extent);hi=Math.min(hi,-projection+extent);
 }
 const c=n.every(x=>x>0)&&span>1e-9&&lo<=0&&hi>=0?strength*4*r*(1-r)*clip(-moment(base)/span,lo,hi):0;
 const f=[add(base[0],u,-c),add(base[1],u,c)];
 return {base,f,before:moment(base),after:moment(f),correct:c,ok:mag(add(add(...f),h,-1))<1e-9&&f.every((v,j)=>mag(v)<=mu*n[j]+1e-9)&&Math.abs(moment(f))<=Math.abs(moment(base))+1e-9};
}
function evaluate({strength},{samples,span,angle,offset,mu,drive,phase}){
 if(!Number.isFinite(strength)||strength<0||strength>1)throw new RangeError('strength');
 const rows=Array.from({length:samples},(_,i)=>{
  const t=i/(samples-1),share=t*t*(3-2*t),n=[700*(1-share),700*share],h=[drive*Math.sin(Math.PI*t+phase),drive*.37*Math.cos(Math.PI*t)],L=[-span/2*Math.cos(angle),-span/2*Math.sin(angle)],R=L.map(x=>-x);
  return solve({L,R,n,h,mu,center:[offset*Math.cos(Math.PI*t),offset*.55],strength});
 });
 const loss=Math.sqrt(rows.reduce((s,x)=>s+x.after**2,0)/samples);
 return {ok:rows.every(x=>x.ok)&&rows[0].correct===0&&rows.at(-1).correct===0,loss,baselineRms:Math.sqrt(rows.reduce((s,x)=>s+x.before**2,0)/samples),maxCorrection:Math.max(...rows.map(x=>Math.abs(x.correct)))};
}
module.exports={solve,evaluate};
