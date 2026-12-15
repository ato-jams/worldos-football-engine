'use strict';
// Artificial recovery paths only: no empirical inputs or UI.
const dt=1/480;
const sub=(a,b)=>a.map((x,j)=>x-b[j]),mag=a=>Math.hypot(...a);
function original(f){
 const out=[];
 for(let j=0;j<=f.samples;j++){
  const u=j/f.samples,arc=Math.sin(Math.PI*u);
  // Forward progress plus a late, temporary clearance detour.
  const s=u*u*(3-2*u),bump=Math.exp(-(((u-f.bumpAt)/f.width)**2));
  out.push([f.distance*s+f.bump*bump*arc**2,
            f.lateral*s+.025*arc*Math.sin(3*Math.PI*u),
            f.height*arc**2]);
 }
 return out;
}
function quality(p){
 let maxA=0,maxV=0,a2=0,j2=0,recA2=0,recJ2=0;
 let v=sub(p[1],p[0]),prev=null;
 for(let j=1;j<=p.length;j++){
  const next=j<p.length?sub(p[j],p[j-1]):[0,0,0],a=sub(next,v);
  const acc=mag(a),change=prev?mag(sub(a,prev))**2:0;
  maxA=Math.max(maxA,acc);maxV=Math.max(maxV,mag(next));
  a2+=acc*acc;j2+=change;
  if(j>=5&&j<p.length){recA2+=acc*acc;recJ2+=change;}
  v=next;prev=a;
 }
 return {maxA,maxV,a2,j2,recA2,recJ2};
}
function safe(p,f){
 return p.every(v=>v.every(Number.isFinite)&&v[2]>=-1e-10&&mag(sub(v,f.obstacle))>=f.radius);
}
function tail(path,first,post,pre=2){
 const last=path.length-1,n=last-first;
 const nodes=[...Array.from({length:pre+1},(_,i)=>i-pre),...Array.from({length:post+1},(_,j)=>n+j)];
 const points=[...path.slice(first-pre,first+1),...Array.from({length:post+1},()=>path[last])];
 const output=path.slice();
 for(let j=1;j<n;j++){
  const p=[0,0,0];
  for(let i=0;i<nodes.length;i++){
   let w=1;
   for(let m=0;m<nodes.length;m++)if(m!==i)w*=(j-nodes[m])/(nodes[i]-nodes[m]);
   for(let a=0;a<3;a++)p[a]+=w*points[i][a];
  }
  output[first+j]=p;
 }
 return output;
}
function evaluate(profile,f){
 const post=profile.post,pre=profile.pre??2;
 if(![1,2,3,4].includes(post)||![1,2,3,4].includes(pre))throw new Error('unsupported endpoint sample count');
 const p=original(f),q=quality(p);
 let best=q,chosen=p,horizon=0;
 if(!safe(p,f))return {ok:false,loss:1e9,reason:'unsafe baseline'};
 for(const frac of [.25,.35,.45,.55,.65]){
  const first=p.length-1-Math.max(10,Math.round((p.length-1)*frac));
  if(first<pre)continue;
  const t=tail(p,first,post,pre),v=quality(t);
  if(!safe(t,f)||Object.keys(best).some(key=>v[key]>best[key]+1e-12))continue;
  if(v.maxA<best.maxA-1e-12||v.a2<best.a2-1e-12){best=v;chosen=t;horizon=p.length-1-first;}
 }
 const ok=safe(chosen,f)&&Object.keys(q).every(key=>best[key]<=q[key]+1e-12)
   &&mag(sub(chosen[0],p[0]))===0&&mag(sub(chosen.at(-1),p.at(-1)))===0;
 // Equal weight for relative peak acceleration, bending energy and
 // temporal jerk; guard individual metrics before scalar aggregation.
 const loss=best.maxA/q.maxA+best.recA2/q.recA2+best.recJ2/q.recJ2;
 return {ok,loss,horizon,peakAccelerationMps2:best.maxA/dt**2,peakSpeedMps:best.maxV/dt,
   accelerationEnergy:best.recA2/dt**4,jerkEnergy:best.recJ2/dt**6};
}
module.exports={evaluate,tail,original,quality,safe};
