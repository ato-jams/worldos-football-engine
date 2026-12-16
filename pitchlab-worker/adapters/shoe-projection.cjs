'use strict';
// Independent synthetic rigid shoe: immutable angle, smooth but unequal
// translation and rotation timetables, padded fixed endpoints. SI units.
const H=1/480, dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), norm=a=>Math.sqrt(dot(a,a));
const dif=(a)=>a.slice(1).map((v,i)=>v.map((x,j)=>x-a[i][j]));
const smooth=t=>{t=Math.max(0,Math.min(1,t));return t*t*t*(10-15*t+6*t*t)};
function evaluate(profile,f){
 const {passes,margin}=profile,{n,length,side,turn,lift,rate,bump}=f;
 if(!Number.isInteger(passes)||passes<0||passes>256||margin<0||margin>.02)return {ok:false,loss:1e9};
 const start=4,end=n-1,m=3*(end-start+1);
 const rows=Array.from({length:n+5},(_,k)=>{
  const t=Math.max(0,Math.min(1,(k-2)/n)), a=turn*smooth(t*rate),s=smooth(t);
  const b=Math.max(0,1-((t-.17)/.09)**2)**3;
  const x=length*s+bump*b,y=side*s,z=lift*64*t**3*(1-t)**3;
  return [-.09,0,.15].map(d=>[x+d*Math.cos(a),y+d*Math.sin(a),z]);
 });
 const series=points=>[0,1,2].map(i=>{const p=points.map(r=>r[i]),v=dif(p),a=dif(v),j=dif(a);return [v,a,j]});
 const measure=points=>series(points).flatMap(orders=>orders.flatMap((order,r)=>{
  const x=order.map(v=>dot(v,v));return [Math.max(...x)/H**(2*(r+1)), x.reduce((s,a)=>s+a,0)/H**(2*(r+1))];
 }));
 const base=measure(rows), data=series(rows),stencils=[[-1,1],[1,-2,1],[-1,3,-3,1]];
 // Compact nonzero index/value pairs for a local finite-difference stencil.
 function grad(order,stencil,lo,hi){
  const g=new Float64Array(m);
  for(let i=lo;i<hi;i++)for(let l=0;l<stencil.length;l++){
   const k=i+l;if(k<start||k>end)continue;
   for(let a=0;a<3;a++)g[(k-start)*3+a]+=order[i][a]*stencil[l];
  }
  const l=norm(g);return l>1e-18?Array.from(g,(v,i)=>[i,v/l]).filter(x=>x[1]!==0):[];
 }
 const product=(g,d)=>g.reduce((s,[i,v])=>s+v*d[i],0);
 const constraints=[];
 for(const orders of data)for(let r=0;r<3;r++){
  const order=orders[r], energy=grad(order,stencils[r],0,order.length);
  if(energy.length)constraints.push(energy);
  const peak=Math.max(...order.map(norm));
  for(let i=0;i<order.length;i++)if(norm(order[i])>=peak*.99){
   const g=grad(order,stencils[r],i,i+1);if(g.length)constraints.push(g);
  }
 }
 const peak=order=>Math.max(...order.map(norm));
 const p=data.map(o=>peak(o[1])),focus=p.indexOf(Math.max(...p));
 const rank=data[focus][1].map(norm),at=rank.indexOf(Math.max(...rank));
 const goal=grad(data[focus][1],stencils[1],at,at+1), dir=new Float64Array(m);
 for(const [i,v] of goal)dir[i]=-v;
 for(let pass=0;pass<passes;pass++){
  let violation=0;
  for(const g of constraints){const v=product(g,dir)+margin;if(v>0){for(const [i,x] of g)dir[i]-=v*x;violation=Math.max(violation,v);}}
  if(violation<1e-9)break;
 }
 let selected=rows,best=base,loss=Math.sqrt(Math.max(base[2],base[8],base[14])),amplitude=0;
 const max=Math.max(...Array.from({length:end-start+1},(_,k)=>norm(dir.slice(3*k,3*k+3))));
 const valid=(trial,metrics)=>metrics.every((x,i)=>x<=base[i]+1e-8*Math.max(1,base[i]))&&
  trial.every((r,k)=>r.every((p,j)=>p[2]>=-1e-12 && ((k>=start&&k<=end)||p.every((x,a)=>x===rows[k][j][a]))));
 if(passes&&max>1e-12&&product(goal,dir)<0)for(const mm of [.005,.02,.08,.32,1.28]){
  const trial=rows.map((r,k)=>r.map(p=>p.map((v,a)=>v+(k>=start&&k<=end?dir[(k-start)*3+a]/max*mm*.001:0))));
  const metrics=measure(trial),l=Math.sqrt(Math.max(metrics[2],metrics[8],metrics[14]));
  if(l<loss && valid(trial,metrics)){selected=trial;best=metrics;loss=l;amplitude=mm;}
 }
 return {ok:valid(selected,best),loss,amplitude,metrics:best};
}
module.exports={evaluate};
