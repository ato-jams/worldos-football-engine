'use strict';
// Independent late-braking synthetic rigid-shoe model, not the Sites program or archive.
// State (x,y,z,theta); solve a local linear least-squares step in (x,y,theta).
const N=v=>Math.hypot(...v),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]),scale=(a,s)=>a.map(x=>x*s);
const plus=(a,b)=>a.map((x,i)=>x+b[i]);
const keys=['center','heel','toe','yaw'];
const smooth=t=>t*t*t*(10+t*(-15+6*t));
function curve(f){
 return Array.from({length:f.n+1},(_,k)=>{
  const t=k/f.n,u=smooth(t),b=64*t**3*(1-t)**3;
  return {p:[f.dx*u,f.dy*u+f.bend*b*Math.exp(-((t-.77)**2)/.035),f.lift*b],
   a:f.angle*u+f.twist*b*Math.exp(-((t-.80)**2)/.06)};
 });
}
function point(f,s,key){
 if(key==='center')return s.p;
 if(key==='yaw')return [0,0,s.a*f.toe];
 const r=key==='heel'?-f.heel:f.toe;
 return plus(s.p,[Math.cos(s.a)*r,Math.sin(s.a)*r,0]);
}
function fields(f,s,key){
 const pts=s.map(r=>point(f,r,key)),d=pts.slice(1).map((p,i)=>sub(p,pts[i]));
 const a=d.slice(1).map((p,i)=>sub(p,d[i])),j=a.slice(1).map((p,i)=>sub(p,a[i]));
 return {speed:Math.max(...d.map(N))*480,peak:Math.max(...a.map(N))*480**2,
 energy:a.reduce((t,r)=>t+N(r)**2,0)*480**4,jerk:j.reduce((t,r)=>t+N(r)**2,0)*480**6};
}
function inspect(f,s){
 const metrics=Object.fromEntries(keys.map(k=>[k,fields(f,s,k)]));
 let ground=Infinity,clear=Infinity,rigid=0;
 for(const r of s){
  const l=point(f,r,'heel'),h=point(f,r,'toe');ground=Math.min(ground,l[2],h[2]);rigid=Math.max(rigid,Math.abs(N(sub(h,l))-f.heel-f.toe));
  for(const ob of f.obstacles){const v=sub(h,l),w=sub(ob.slice(0,3),l),u=Math.max(0,Math.min(1,dot(v,w)/dot(v,v)));clear=Math.min(clear,N(sub(w,scale(v,u)))-ob[3]);}
 }
 return {metrics,ground,clear,rigid};
}
function solve(f,s,profile){
 const first=Math.max(2,Math.floor(f.n*profile.start)),last=f.n-2,m=3*(last-first-1),B=11;
 const rows=Array.from({length:m},()=>new Float64Array(B+1)),rhs=new Float64Array(m);
 for(let i=0;i<m;i++)rows[i][0]=profile.stay;
 const baseToe=fields(f,s,'toe').peak/480**2;
 for(const key of keys)for(const [stencil,cost] of [[[1,-2,1],1],[[-1,3,-3,1],profile.jerkWeight]]){
  for(let k=0;k<s.length-stencil.length+1;k++){
   let residual=[0,0,0],J=[];
   for(let r=0;r<stencil.length;r++){
    const t=k+r,c=stencil[r],p=s[t];residual=plus(residual,scale(point(f,p,key),c));
    if(t<=first||t>=last)continue;
    const i=3*(t-first-1),radius=key==='heel'?-f.heel:key==='toe'?f.toe:0;
    if(key!=='yaw')J.push([i,[c,0,0]],[i+1,[0,c,0]]);
    J.push([i+2,key==='yaw'?[0,0,c]:[-Math.sin(p.a)*radius*c/f.toe,Math.cos(p.a)*radius*c/f.toe,0]]);
   }
   const weight=cost*(key==='yaw'?(stencil.length===4?profile.yawJerk:profile.angularWeight):1)*(key==='toe'&&stencil.length===3?1+profile.bias*(N(residual)/baseToe)**6:1);
   for(const [i,v] of J){rhs[i]-=weight*dot(v,residual);for(const [j,w] of J)if(i>=j)rows[i][i-j]+=weight*dot(v,w);}
  }
 }
 const L=Array.from({length:m},()=>new Float64Array(B+1));
 for(let i=0;i<m;i++)for(let j=Math.max(0,i-B);j<=i;j++){
  let sum=rows[i][i-j];for(let k=Math.max(0,i-B,j-B);k<j;k++)sum-=L[i][i-k]*L[j][j-k];
  if(i===j&&sum<=0)throw Error('non-SPD');
  L[i][i-j]=i===j?Math.sqrt(sum):sum/L[j][0];
 }
 const x=rhs.slice();
 for(let i=0;i<m;i++){for(let j=Math.max(0,i-B);j<i;j++)x[i]-=L[i][i-j]*x[j];x[i]/=L[i][0];}
 for(let i=m-1;i>=0;i--){for(let j=i+1;j<=Math.min(m-1,i+B);j++)x[i]-=L[j][j-i]*x[j];x[i]/=L[i][0];}
 // Verify normal-equation residual. This catches bandwidth/index mistakes.
 let error=0;
 for(let i=0;i<m;i++){
  let v=-rhs[i];for(let j=Math.max(0,i-B);j<=Math.min(m-1,i+B);j++)v+=rows[Math.max(i,j)][Math.abs(i-j)]*x[j];
  error=Math.max(error,Math.abs(v));
 }
 return {first,last,x,error};
}
function evaluate(profile,f){
 const s=curve(f),base=inspect(f,s);
 let chosen=base,amplitude=0,yaw=0,error=0,fixed=true;
 if(profile.enabled===1){
  const q=solve(f,s,profile);error=q.error;
  for(const gain of [.125,.25,.5,1]){
   let maxMove=0,maxYaw=0;
   const trial=s.map((r,k)=>{
    if(k<=q.first||k>=q.last)return r;
    const i=3*(k-q.first-1),delta=[q.x[i]*gain,q.x[i+1]*gain,0],a=q.x[i+2]*gain/f.toe;
    maxMove=Math.max(maxMove,N(delta));maxYaw=Math.max(maxYaw,Math.abs(a));
    return {p:plus(r.p,delta),a:r.a+a};
   });
   const t=inspect(f,trial),guard=keys.every(key=>Object.keys(t.metrics[key]).every(metric=>t.metrics[key][metric]<=base.metrics[key][metric]+1e-7));
   const boundary=trial.every((r,k)=>(k>q.first&&k<q.last)||r===s[k]);
   if(guard&&boundary&&maxMove<=.018&&maxYaw<=.08&&t.ground>=-1e-10&&t.clear>=0&&t.rigid<1e-10&&t.metrics.toe.peak<chosen.metrics.toe.peak){
    chosen=t;amplitude=maxMove;yaw=maxYaw;fixed=boundary;
   }
  }
 }
 return {ok:fixed&&chosen.ground>=-1e-10&&chosen.clear>=0&&chosen.rigid<1e-10&&error<1e-9&&[0,1].includes(profile.enabled),loss:chosen.metrics.toe.peak,...chosen,amplitude,yaw,error,fixed};
}
module.exports={evaluate,curve,solve};
