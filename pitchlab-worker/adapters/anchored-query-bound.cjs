'use strict';
// Synthetic expanded local query-box parity. No game or human dimensions.
// Existing query evaluation is the oracle; null is a query-domain result,
// not a statement about collision, contact or continuous swept clearance.
const E=1e-6, LIMIT=1024;
const abs=Math.abs, max=Math.max,min=Math.min;
const vec=(x)=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite);
function pivot(q){
 return q.free?0:Math.sin(q.pitch)>=0?q.pivots[0]:q.pivots[1];
}
function frame(q){
 const ch=Math.cos(q.yaw),sh=Math.sin(q.yaw),co=Math.cos(q.pitch),si=Math.sin(q.pitch),p=pivot(q),f=[ch*co,sh*co,si],u=[-ch*si,-sh*si,co],s=[Math.cos(q.yaw+Math.PI/2),Math.sin(q.yaw+Math.PI/2),0];
 const o=q.anchor.map((x,i)=>x+[ch*p*(1-co),sh*p*(1-co),-p*si][i]);
 return {f,u,s,o};
}
function dot(a,b){return a.reduce((s,v,i)=>s+v*b[i],0)}
function toWorld(q,p){
 const {f,u,s,o}=frame(q);return o.map((v,i)=>v+f[i]*p[0]+s[i]*p[1]+u[i]*p[2]);
}
function local(q){
 const {f,u,s,o}=frame(q),r=q.ball.map((v,i)=>v-o[i]),a=[dot(r,f)/q.scale,dot(r,s)/q.scale,dot(r,u)/q.scale],e=q.radius/q.scale+q.padding;
 if(a.some((v,i)=>v<q.lo[i]-e||v>q.hi[i]+e))return null;
 // Stand-in for a same-version downstream query; it must be bit-identical.
 return a;
}
function domain(q){
 return vec(q.anchor)&&vec(q.ball)&&vec(q.lo)&&vec(q.hi)&&q.lo.every((v,i)=>v<=q.hi[i]&&abs(v)<=2&&abs(q.hi[i])<=2)&&
 q.anchor.every(x=>abs(x)<=LIMIT)&&q.ball.every(x=>abs(x)<=LIMIT)&&Number.isFinite(q.yaw)&&abs(q.yaw)<=LIMIT&&Number.isFinite(q.pitch)&&abs(q.pitch)<=LIMIT&&
 Number.isFinite(q.scale)&&q.scale>=.25&&q.scale<=4&&Number.isFinite(q.radius)&&q.radius>=0&&q.radius<=1&&Number.isFinite(q.padding)&&q.padding>=0&&q.padding<=1&&
 Array.isArray(q.pivots)&&q.pivots.length===2&&q.pivots.every(x=>Number.isFinite(x)&&abs(x)<=q.scale)&&typeof q.free==='boolean';
}
function sphere(q,mode){
 const widen=q.radius+q.padding*q.scale+E*(1+q.scale+q.radius)
 const hx=max(abs(q.lo[0]),abs(q.hi[0]))*q.scale+widen,hy=max(abs(q.lo[1]),abs(q.hi[1]))*q.scale+widen,hz=max(abs(q.lo[2]),abs(q.hi[2]))*q.scale+widen;
 const r2=hx*hx+hy*hy+hz*hz;
 const p=q.free?0:mode===1||abs(q.pitch)>Math.PI?max(abs(q.pivots[0]),abs(q.pivots[1])):abs(q.pivots[q.pitch>=0?0:1]);
 // At pitch zero both pivots produce zero translation; branch sign cannot affect it.
 // At +/-pi include max pivot to avoid sin sign ambiguity.
 const b=q.free?0:(mode===1?2*max(abs(q.pivots[0]),abs(q.pivots[1])):min(abs(q.pitch),2)*(abs(q.pitch)<Math.PI?p:max(abs(q.pivots[0]),abs(q.pivots[1]))));
 return {r2,b};
}
function rejects(q,mode){
 if(!mode||!domain(q))return false;
 const x=q.ball[0]-q.anchor[0],y=q.ball[1]-q.anchor[1],z=q.ball[2]-q.anchor[2],d2=x*x+y*y+z*z,{r2,b}=sphere(q,mode);
 if(mode!==3)return d2>(Math.sqrt(r2)+b)**2;
 // Equivalent strict real-arithmetic comparison of squared distances,
 // without sqrt. Positive residual is necessary before squaring.
 const w=d2-r2-b*b;
 return w>0&&w*w>4*r2*b*b;
}
function query(q,mode,w){
 w.calls++;
 if(mode){w.worldTests++;if(rejects(q,mode)){w.worldRejects++;return null;}}
 w.localCalls++;const v=local(q);if(v===null)w.localRejects++;return v;
}
const work=()=>({calls:0,worldTests:0,worldRejects:0,localCalls:0,localRejects:0});
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function fixtures(rec){
 const r=rng(rec.seed),out=[];
 for(let j=0;j<64;j++){
  const scale=.55+2.3*r(),yaw=(r()-.5)*12,mode=j%3,sign=j%2?1:-1;
  let pitch=mode===0?sign*(.05+1.35*r()):mode===1?sign*.35*r():sign*(Math.PI+(2*r()-1)*.2);
  if(j%17===0)pitch=0;
  const q={anchor:[(r()-.5)*(rec.family?1500:150),(r()-.5)*150,.1+r()],yaw,pitch,scale,radius:.008+.22*r(),padding:.004+.035*r(),
   lo:[-.04-.13*r(),-.06-.11*r(),-.02*r()],hi:[.07+.19*r(),.06+.13*r(),.04+.10*r()],pivots:[-(.03+.10*r())*scale,(.06+.19*r())*scale],free:(j+rec.index)%4===0,ball:[0,0,0]};
  let e=q.radius/scale+q.padding,ls=q.lo.map(x=>(x-e)*scale),hs=q.hi.map(x=>(x+e)*scale),v=ls.map((l,i)=>l+r()*(hs[i]-l));
  if(j%8===0||j%8===1){ // on / inside / outside actual expanded face, near roundoff
   const k=(j+rec.index)%3;v[k]=(j%2?ls[k]:hs[k])+(j%3-1)*1e-12;
  } else if(j%8===2){v=hs.map((h,i)=>(j%2===i%2?ls[i]:h)-(i?1:-1)*1e-10);}
  else if(j%8===3){v=v.map(x=>x*1.7);}
  else if(j%8===4||j%8===5){v=v.map(x=>x*6+(r()-.5)*1.7);}
  else if(j%8===6){v=v.map(x=>x*12+(r()-.5)*5);}
  else if(j%8===7){v=v.map(x=>x*18+(r()-.5)*16);}
  q.ball=toWorld(q,v);
  // Unsupported finite state must fall through; don't pretend it is invalid game state.
  if(j===63){q.anchor[0]+=4096;q.ball[0]+=4096;}
  out.push(q);
 }
 return out;
}
function evaluate({mode},rec){
 if(![0,1,2,3].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const a=work(),b=work(),rows=[];
 for(const q of fixtures(rec)){
  const x=query(q,0,a),y=mode?query(q,mode,b):x,mis=Number(JSON.stringify(x)!==JSON.stringify(y)),falseReject=Number(x!==null&&y===null),falseKeep=Number(x===null&&y!==null);
  rows.push({referenceNull:x===null,resultNull:y===null,mismatch:mis,falseReject,falseKeep});
 }
 if(!mode)Object.assign(b,a);
 const sum=k=>rows.reduce((s,x)=>s+x[k],0);
 return {ok:sum('mismatch')===0,loss:b.localCalls/a.localCalls,rows,views:rows.length,mismatches:sum('mismatch'),falseReject:sum('falseReject'),falseKeep:sum('falseKeep'),referenceWork:a,trialWork:b};
}
module.exports={frame,toWorld,local,domain,sphere,rejects,query,work,fixtures,evaluate};
