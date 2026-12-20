'use strict';
// Synthetic fixed-pose boot gap guard with expanded query box. No game code.
// The exact baseline uses nearest boundary triangles, NOT solid penetration.
const add=(a,b)=>a.map((v,i)=>v+b[i]), sub=(a,b)=>a.map((v,i)=>v-b[i]), mul=(a,k)=>a.map(v=>v*k), dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0), norm=a=>Math.hypot(...a);
const V=x=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite);
const T=1e-8;
function frame(f){
 const cy=Math.cos(f.yaw),sy=Math.sin(f.yaw),cp=Math.cos(f.pitch),sp=Math.sin(f.pitch);
 const axes=[[cy*cp,sy*cp,sp],[-sy,cy,0],[-cy*sp,-sy*sp,cp]];
 return {axes,toLocal:p=>axes.map(a=>dot(sub(p,f.origin),a)/f.scale),toWorld:p=>axes.reduce((v,a,i)=>add(v,mul(a,p[i]*f.scale)),f.origin.slice())};
}
const faces=[[0,2,1],[1,2,3],[4,5,6],[5,7,6],[0,1,4],[1,5,4],[2,6,3],[3,6,7],[0,4,2],[2,4,6],[1,3,5],[3,7,5]];
function vertices(f){return Array.from({length:8},(_,k)=>f.lo.map((v,i)=>(k>>i&1)?f.hi[i]:v));}
function triangleDist2(p,a,b,c){
 // Orthogonal face projection when barycentric interior, else segment distance.
 const ab=sub(b,a),ac=sub(c,a),ap=sub(p,a),aa=dot(ab,ab),bb=dot(ab,ac),cc=dot(ac,ac),d=dot(ap,ab),e=dot(ap,ac),den=aa*cc-bb*bb;
 const u=(cc*d-bb*e)/den,v=(aa*e-bb*d)/den;
 if(u>=0&&v>=0&&u+v<=1)return dot(sub(ap,add(mul(ab,u),mul(ac,v))),sub(ap,add(mul(ab,u),mul(ac,v))));
 let best=Infinity;
 for(const [x,y] of [[a,b],[b,c],[c,a]]){const r=sub(y,x),t=Math.max(0,Math.min(1,dot(sub(p,x),r)/dot(r,r))),z=sub(p,add(x,mul(r,t)));best=Math.min(best,dot(z,z));}
 return best;
}
function valid(f,p,R){
 return !!(f&&V(f.origin)&&V(p)&&V(f.lo)&&V(f.hi)&&f.lo.every((v,i)=>f.hi[i]-v>1e-4)&&
 [...f.lo,...f.hi].every(v=>Math.abs(v)<=2)&&[...p,...f.origin].every(v=>Math.abs(v)<=1024)&&
 [f.yaw,f.pitch,f.scale,f.radius,f.pad,R].every(Number.isFinite)&&Math.abs(f.yaw)<=16&&Math.abs(f.pitch)<=Math.PI/2&&f.scale>=.25&&f.scale<=4&&f.radius>0&&f.radius<1&&f.pad>0&&f.pad<.2&&R>=0&&R<1&&Number.isInteger(f.rev)&&typeof f.cacheable==='boolean');
}
function calcExact(f,p,w){
 w.queries++;
 const q=frame(f).toLocal(p),e=(f.radius+f.pad)/f.scale;
 if(q.some((v,i)=>v<f.lo[i]-e||v>f.hi[i]+e)){w.boxFallback++;return f.pad;}
 const verts=vertices(f);
 let nearest=Infinity;
 for(const t of faces){w.triangles++;nearest=Math.min(nearest,triangleDist2(q,...t.map(i=>verts[i])));}
 return Math.sqrt(nearest)*f.scale-f.radius;
}
// Independent boundary oracle: rectangular solid outside distance, interior
// distance to closest face. Expanded query-box fallback is checked separately.
function independentGap(f,p){
 const cy=Math.cos(f.yaw),sy=Math.sin(f.yaw),cp=Math.cos(f.pitch),sp=Math.sin(f.pitch),dx=p[0]-f.origin[0],dy=p[1]-f.origin[1],dz=p[2]-f.origin[2];
 const u=(dx*cy+dy*sy)*cp+dz*sp,v=-dx*sy+dy*cy,z=-(dx*cy+dy*sy)*sp+dz*cp,q=[u,v,z].map(v=>v/f.scale);
 const e=(f.radius+f.pad)/f.scale;
 if(q.some((v,i)=>v<f.lo[i]-e||v>f.hi[i]+e))return {gap:f.pad,box:true};
 const d=q.map((v,i)=>Math.max(f.lo[i]-v,0,v-f.hi[i]));
 const d0=d.some(x=>x>0)?Math.hypot(...d):Math.min(...q.map((v,i)=>Math.min(v-f.lo[i],f.hi[i]-v)));
 return {gap:d0*f.scale-f.radius,box:false};
}
const stamp=f=>[...f.origin,f.yaw,f.pitch,f.scale,f.radius,f.pad,...f.lo,...f.hi,f.rev,f.cacheable];
const same=(a,b)=>a.length===b.length&&a.every((x,i)=>Object.is(x,b[i]));
const work=()=>({queries:0,triangles:0,boxFallback:0,checks:0,keyMiss:0,exactReuse:0,boundReuse:0,boundFailed:0,invalid:0,uncacheable:0});
const eps=f=>1e-9*(2+f.scale);
const clear=(gap,f,R)=>gap-R-eps(f)>T;
function check(f,p,R,cache,mode,w){
 if(!valid(f,p,R)){w.invalid++;cache.entry=null;return {state:'unknown',lower:null,mode:'invalid'};}
 const key=mode&&f.cacheable?stamp(f):null;
 if(key){
  w.checks++;
  const c=cache.entry;
  if(c&&same(key,c.key)){
   if(same(p,c.p)){w.exactReuse++;return {state:clear(c.gap,f,R)?'clear':'unknown',lower:c.gap,mode:'exact-reuse'};}
   // min(anchor gap, pad) is essential: null on an expanded query AABB can
   // lower a previously larger exact gap discontinuously. Every triangle
   // lies inside the unexpanded box, so outside query => true distance-r>=pad.
   // Distance to the fixed closed triangle set is 1-Lipschitz. Roundoff
   // deliberately overbounded for this bounded meter-scale domain.
   const lower=Math.min(c.gap,f.pad)-norm(sub(p,c.p))-2e-10*(1+Math.max(...p.map(Math.abs),...c.p.map(Math.abs),...f.origin.map(Math.abs),f.scale));
   if(clear(lower,f,R)){w.boundReuse++;return {state:'clear',lower,mode:'bound-reuse'};}
   w.boundFailed++;
  }else w.keyMiss++;
 }else if(mode)w.uncacheable++;
 const g=calcExact(f,p,w);
 cache.entry=key?{key,p:p.slice(),gap:g}:null;
 return {state:clear(g,f,R)?'clear':'unknown',lower:g,mode:'direct'};
}
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function make(rec){
 const r=rng(rec.seed),hz=rec.family?[360,500,600][rec.index%3]:480,n=rec.family?620+rec.index%100:720;
 const scale=.7+1.5*r(),origin=[(r()-.5)*(rec.family?130:8),(r()-.5)*(rec.family?45:5),.01+r()*.1],yaw=(r()-.5)*5,pitch=(r()-.5)*.65;
 const lo=[-.08-r()*.06,-.025-r()*.015,0],hi=[.11+r()*.04,.035+r()*.02,.045+r()*.04],radius=.045+.075*r(),pad=.012+.033*r();
 const f0={origin,yaw,pitch,scale,lo,hi,radius,pad,rev:1,cacheable:true};
 const f1={...f0,origin:add(origin,[.32+.10*r(),.25+.1*r(),0]),yaw:yaw+.2,pitch:0,lo:[...lo],hi:[...hi],rev:2};
 const variant=rec.index%10;
 // start on local upper-X side, alternate boundary/inside/mid/far starts.
 const targetGap=[.08,.003,.000001,-.002,.04,pad,.001,2e-8,.10,.006][variant];
 let p=frame(f0).toWorld([hi[0]+(radius+targetGap)/scale,(lo[1]+hi[1])*.5,hi[2]*.5]);
 // Holdout has independent clock/speed/direction/scale and translations.
 const theta=r()*Math.PI*2,speed=(.03+.19*r())*(rec.family?1.3:1);
 let v=variant===0?[0,0,0]:[Math.cos(theta)*speed,Math.sin(theta)*speed,0];
 if(variant===2||variant===3||variant===7)v=[-Math.cos(yaw)*speed,-Math.sin(yaw)*speed,0];
 const rows=[];
 let f=[f0,f1];
 for(let i=0;i<n;i++){
  const R=norm(v)/hz+2e-6;
  let feet=f;
  if(i===121&&variant===4){f=[{...f[0],origin:add(f[0].origin,[.035,-.01,0])},f[1]];feet=f;}
  if(i===220&&variant===5){f=[{...f[0],yaw:f[0].yaw+.1,rev:3},f[1]];feet=f;}
  if(i===331&&variant===6){f=[{...f[0],radius:f[0].radius+.01,pad:f[0].pad*.75},f[1]];feet=f;}
  if(i===145&&variant===8){f=[{...f[0],hi:f[0].hi.map((v,k)=>v+(k===0?.03:0)),rev:4},f[1]];feet=f;}
  if(variant===9&&i>=200&&i<260)feet=[{...f[0],origin:add(f[0].origin,[.002*Math.sin(i),0,0]),cacheable:false},f[1]];
  if(variant===9&&i===301)feet=[{...f[0],pitch:Math.PI},f[1]];
  if(variant===1&&i===400)p=add(p,[.09,-.08,0]); // unexpected observation; no replay assumption.
  if(variant===7&&i===130)rows.push({feet,p:p.slice(),R:-1}); // malformed guard input
  rows.push({feet,p:p.slice(),R:variant===0&&i%23===0?.005:R});
  p=add(p,mul(v,1/hz));v=mul(v,variant===0?0:.985);
  if(norm(v)<1e-6)v=[0,0,0];
 }
 return rows;
}
function run(rows,mode,oracle=false){
 const w=work(),caches=[{},{}],states=[],counts={clear:0,unknown:0};
 let maxResidual=0,oracleMismatch=0,boundAboveOracle=0;
 for(const row of rows)for(let j=0;j<2;j++){
  const f=row.feet[j],p=row.p,R=row.R,x=check(f,p,R,caches[j],mode,w);states.push(x.state);counts[x.state]++;
  if(oracle&&valid(f,p,R)){
   const o=independentGap(f,p).gap;
   // Boundary arithmetic can differ exactly at tolerance. Fixtures avoid
   // cross-oracle ambiguity; tests independently target exact comparisons.
   if(x.state!==(clear(o,f,R)?'clear':'unknown'))oracleMismatch++;
   if(x.mode==='direct'||x.mode==='exact-reuse')maxResidual=Math.max(maxResidual,Math.abs(o-x.lower));
   if(x.mode==='bound-reuse'&&x.lower>o+1e-10)boundAboveOracle++;
  }
 }
 return {w,states,counts,maxResidual,oracleMismatch,boundAboveOracle};
}
function evaluate({mode},rec){
 if(![0,1].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=make(rec),a=run(rows,0,true),b=mode?run(rows,1,true):a;
 let falseClear=0,falseReject=0;
 for(let i=0;i<a.states.length;i++){if(b.states[i]==='clear'&&a.states[i]!=='clear')falseClear++;if(b.states[i]!=='clear'&&a.states[i]==='clear')falseReject++;}
 return {ok:!falseClear&&!falseReject&&!a.oracleMismatch&&!b.oracleMismatch&&!b.boundAboveOracle&&a.maxResidual<1e-10&&b.maxResidual<1e-10,loss:b.w.queries/Math.max(1,a.w.queries),ticks:rows.length,referenceWork:a.w,trialWork:b.w,counts:a.counts,falseClear,falseReject,oracleMismatch:a.oracleMismatch+b.oracleMismatch,boundAboveOracle:b.boundAboveOracle,maxResidual:Math.max(a.maxResidual,b.maxResidual)};
}
module.exports={frame,make,run,evaluate,check,calcExact,work,valid,independentGap,clear};
