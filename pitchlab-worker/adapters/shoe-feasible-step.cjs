'use strict';
// Standalone generated unloaded shoe trajectory. No real or private inputs.
// Translation along one known direction gives affine sample differences.
// Each raw squared peak/energy guard defines a convex quadratic interval.
const H=1/480, dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), sq=a=>dot(a,a);
const D=[[-1,1],[1,-2,1],[-1,3,-3,1]];
const dif=(rows,c)=>Array.from({length:rows.length-c.length+1},(_,i)=>[0,1,2].map(k=>c.reduce((s,w,j)=>s+w*rows[i+j][k],0)));
const smooth=t=>t**3*(10-15*t+6*t*t);
function evaluate({mode},f){
 const {n,length,side,turn,lift,bump,center,width}=f;
 if(![0,1,2].includes(mode)||!Number.isInteger(n)||n<35||n>150||![length,side,turn,lift,bump,center,width].every(Number.isFinite)||lift<=0||width<=0)return {ok:false,loss:1e9};
 const extent=.0016,first=4,last=n-2;
 const window=(r,l)=>r===1?[[0,l],[5,Math.min(l,n+1)],[0,Math.min(4,l)],[n-11,Math.min(l,n+1)]]:r===2?[[0,l],[4,Math.min(l,n)]]:[[0,l]];
 const shape=Array.from({length:n+5},(_,j)=>{
  const t=Math.min(1,Math.max(0,(j-2)/n));
  return j<first||j>last?0:Math.max(0,1-((t-center)/width)**2)**3*Math.cos((t-center)/width*3*Math.PI);
 });
 const offsets=shape.map(b=>[-b,-.3*b,0]);
 const rows=[-.09,0,.15,.025,-.03].map(radius=>shape.map((b,j)=>{
  const t=Math.min(1,Math.max(0,(j-2)/n)),s=smooth(t),a=turn*s;
  return [length*s+radius*Math.cos(a)+bump*b,side*s+radius*Math.sin(a)+bump*.3*b,lift*64*t**3*(1-t)**3];
 }));
 const base=rows.map(p=>D.map(c=>dif(p,c))),direction=D.map(c=>dif(offsets,c));
 const measure=orders=>orders.flatMap((v,r)=>window(r,v.length).flatMap(([a,b])=>{
  const s=v.slice(a,b).map(sq);return [Math.max(...s),s.reduce((x,y)=>x+y,0)];
 }));
 const baseMetrics=base.map(measure);
 const objective=t=>Math.max(...base.flatMap(o=>o[1].map((v,j)=>sq(v.map((x,k)=>x+t*direction[1][j][k])))));
 function check(t){
  const trial=rows.map(p=>p.map((v,j)=>v.map((x,k)=>x+t*offsets[j][k])));
  const exact=trial.map(p=>D.map(c=>dif(p,c))),metrics=exact.map(measure);
  const ok=t>=0&&t<=extent&&trial.every((p,i)=>p.every((v,j)=>v[2]>=-1e-12&&((j>=first&&j<=last)||v.every((x,k)=>x===rows[i][j][k]))))&&
   metrics.every((m,i)=>m.every((v,j)=>v<=baseMetrics[i][j]+1e-19));
  return {ok,loss:Math.sqrt(Math.max(...exact.flatMap(o=>o[1].map(sq))))/H**2,metrics,t};
 }
 let best=check(0);
 const grid=[0,.000005,.00002,.00008,.00032,.00128];
 function select(t){const x=check(t);if(x.ok&&x.loss<best.loss)best=x;}
 for(const t of grid)select(t);
 let bound=extent;
 if(mode){
  // Solve A*t^2+B*t <= C with nonnegative C, using a stable positive root.
  function restrict(A,B,C){
   C=Math.max(0,C);
   if(A<1e-30){if(B>0)bound=Math.min(bound,C/B);return;}
   const d=Math.sqrt(B*B+4*A*C);
   bound=Math.min(bound,B>=0?(C===0?0:2*C/(d+B)):(d-B)/(2*A));
  }
  for(const orders of base)for(let r=0;r<3;r++){
   const v=orders[r],d=direction[r];
   for(const [a,b] of window(r,v.length)){
    const p=Math.max(...v.slice(a,b).map(sq));
    let A=0,B=0;
    for(let j=a;j<b;j++){
     const x=sq(d[j]),y=2*dot(v[j],d[j]);
     restrict(x,y,p-sq(v[j]));A+=x;B+=y;
    }
    restrict(A,B,0);
   }
  }
  const end=bound*(1-1e-9);
  if(mode===1)for(const frac of [1,.75,.5,.25])select(end*frac);
  if(mode===2&&end>0){
   // The maximum of convex quadratics is convex; bounded ternary
   // minimization does not assume the best point is the interval end.
   let a=0,b=end;
   for(let i=0;i<48;i++){
    const x=(2*a+b)/3,y=(a+2*b)/3;
    if(objective(x)<=objective(y))b=y;else a=x;
   }
   for(const t of [end,(a+b)/2,end*.5])select(t);
  }
 }
 return {...best,bound};
}
module.exports={evaluate};
