'use strict';
// Public artificial static normal-pressure feasibility, not body dynamics.
// For a prescribed CoP and known total normal force, find the achievable
// interval of a variable load share. No friction, yaw or human GRF inferred.
const EPS=1e-8,ATOL=1e-9,add=(a,b)=>[a[0]+b[0],a[1]+b[1]],sub=(a,b)=>[a[0]-b[0],a[1]-b[1]],mul=(a,k)=>[a[0]*k,a[1]*k],dot=(a,b)=>a[0]*b[0]+a[1]*b[1],cross=(a,b)=>a[0]*b[1]-a[1]*b[0],norm=a=>Math.hypot(...a),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const flags=['fixedPatches','coplanar','knownCop','knownTotalNormal','knownPreviousLoad','knownSlew','knownCaps','sameReference'];
const vec=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite)&&norm(v)<1e4;
function hull(points){
 const p=points.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]).filter((x,i,s)=>!i||x[0]!==s[i-1][0]||x[1]!==s[i-1][1]);if(p.length<3)return p;
 const chain=q=>{const r=[];for(const x of q){while(r.length>=2&&cross(sub(r.at(-1),r.at(-2)),sub(x,r.at(-1)))<=0)r.pop();r.push(x);}return r;};
 return chain(p).slice(0,-1).concat(chain(p.slice().reverse()).slice(0,-1));
}
function margin(poly,x=[0,0]){
 if(poly.length<3)return -Infinity;
 return Math.min(...poly.map((p,i)=>{const e=sub(poly[(i+1)%poly.length],p);return cross(e,sub(x,p))/norm(e);}));
}
function prepare(f){
 if(!f||!flags.every(k=>f[k]===true)||!vec(f.cop)||!Array.isArray(f.patches)||f.patches.length!==2||!f.patches.every(p=>Array.isArray(p)&&p.length>=3&&p.length<=16&&p.every(vec))||
  !Array.isArray(f.cap)||f.cap.length!==2||![f.total,f.previous,f.slew,f.dt,f.lower,f.upper,f.target,...f.cap].every(Number.isFinite)||
  f.total<1e-7||f.total>1e6||f.previous<0||f.previous>1||f.slew<0||f.slew>1e4||f.dt<0||f.dt>10||f.lower<0||f.upper>1||f.lower>f.upper||f.cap.some(c=>c<0||c>1e6))
  return {kind:'unknown',reason:'unknown-premise'};
 // Center before any geometry to reduce world-translation cancellation.
 const p=f.patches.map(poly=>hull(poly.map(x=>sub(x,f.cop))));
 const tol=EPS*Math.max(1,...p.flat().map(norm));
 if(p.some(poly=>poly.length<3||Math.abs(poly.reduce((s,x,i)=>s+cross(x,poly[(i+1)%poly.length]),0))<tol*tol*16))return {kind:'unknown',reason:'degenerate-patch'};
 const delta=f.slew*f.dt,lo=Math.max(0,f.lower,f.previous-delta,1-f.cap[1]/f.total),hi=Math.min(1,f.upper,f.previous+delta,f.cap[0]/f.total);
 if(lo>hi+ATOL)return {kind:'empty',reason:'load-bounds'};
 if(lo>hi)return {kind:'unknown',reason:'load-boundary'};
 return {kind:'ok',p,tol,lo,hi,target:f.target,total:f.total,cap:f.cap,previous:f.previous,delta};
}
function pairVertices(ctx,alpha){
 const v=[];for(const p of ctx.p[0])for(const q of ctx.p[1])v.push({p,q,s:add(mul(p,alpha),mul(q,1-alpha))});return v;
}
function rangeHull(ctx){
 const pair=pairVertices(ctx,ctx.lo).concat(ctx.lo===ctx.hi?[]:pairVertices(ctx,ctx.hi));return {poly:hull(pair.map(v=>v.s)),pairs:pair.length};
}
function result(kind,reason,counts={},range=null,selected=null,witness=null){
 return {kind,reason,range,selected,witness,triples:0,pairVertices:0,supportEvaluations:0,inequalities:0,...counts};
}
function checkWitness(ctx,a,c){
 if(!c||!Number.isFinite(a))return {ok:false,residual:1e9,loadViolation:1e9,patchViolation:1e9};
 const residual=norm(add(mul(c[0],a),mul(c[1],1-a))),loadViolation=Math.max(0,(ctx.lo-a)*ctx.total,(a-ctx.hi)*ctx.total,-a*ctx.total,(a-1)*ctx.total,a*ctx.total-ctx.cap[0],(1-a)*ctx.total-ctx.cap[1],(Math.abs(a-ctx.previous)-ctx.delta)*ctx.total);
 const patchViolation=Math.max(0,-margin(ctx.p[0],c[0]),-margin(ctx.p[1],c[1]));
 return {ok:residual<=ctx.tol*8&&patchViolation<=ctx.tol*8&&loadViolation<=ATOL*Math.max(1,ctx.total)*8,residual,loadViolation,patchViolation};
}
// Independent exact LP oracle. Lift each original vertex to (x,y,alpha)
// with alpha=1 for patch 1 and 0 for patch 2. Fix resultant CoP at 0.
// Extreme feasible mixtures have <=3 nonzero weights (3 linear equality
// constraints). Enumerate all vertex singles/pairs/triples; compute min/max
// alpha, then intersect the externally supplied slew/cap interval.
// This does not use support-function inequalities.
function liftInterval(ctx){
 const vertices=ctx.p.flatMap((poly,k)=>poly.map(p=>({p,k}))),n=vertices.length;
 let min=null,max=null,triples=0;
 const consider=(idx,w)=>{
  if(w.some(x=>x < -ATOL))return;const a=idx.reduce((s,k,i)=>s+(vertices[k].k===0?w[i]:0),0);
  if(!Number.isFinite(a)||a< -ATOL||a>1+ATOL)return;
  const v={a:clamp(a,0,1),idx,w};if(min===null||v.a<min.a)min=v;if(max===null||v.a>max.a)max=v;
 };
 for(let i=0;i<n;i++){
  const x=vertices[i].p;if(norm(x)<=ctx.tol*.01)consider([i],[1]);
  for(let j=i+1;j<n;j++){
   const y=vertices[j].p,e=sub(y,x),ee=dot(e,e);if(ee>0){const t=-dot(x,e)/ee;if(t>=-ATOL&&t<=1+ATOL&&norm(add(x,mul(e,t)))<=ctx.tol*.01)consider([i,j],[1-t,t]);}
   for(let k=j+1;k<n;k++){
    triples++;const z=vertices[k].p,g=sub(z,x),d=mul(x,-1),den=cross(e,g);if(Math.abs(den)<=ctx.tol*ctx.tol*.01)continue;
    const b=cross(d,g)/den,c=cross(e,d)/den;consider([i,j,k],[1-b-c,b,c]);
   }
  }
 }
 return {min,max,triples,vertices};
}
function liftWitness(ctx,lift,a){
 if(!lift.min||!lift.max)return null;
 const {min,max,vertices}=lift,span=max.a-min.a,t=span>ATOL?clamp((a-min.a)/span,0,1):0;
 const sum=[[0,0],[0,0]],w=[0,0];
 for(const [x,k] of [[min,1-t],[max,t]])for(let j=0;j<x.idx.length;j++){const v=vertices[x.idx[j]],m=x.w[j]*k;sum[v.k]=add(sum[v.k],mul(v.p,m));w[v.k]+=m;}
 return sum.map((p,i)=>w[i]>1e-12?mul(p,1/w[i]):ctx.p[i][0].slice());
}
function exactPrepared(ctx){
 // Restricted range hull is the independent convex projection of all
 // admissible alpha cross-sections: hull of endpoint pair-sum polygons.
 const h=rangeHull(ctx),m=margin(h.poly);
 if(h.poly.length<3||!Number.isFinite(m))return result('unknown','degenerate-range',{pairVertices:h.pairs});
 if(m < -ctx.tol)return result('empty','range-hull',{pairVertices:h.pairs});
 if(m <= ctx.tol)return result('unknown','geometric-boundary',{pairVertices:h.pairs});
 const lift=liftInterval(ctx),counts={pairVertices:h.pairs,triples:lift.triples};
 if(!lift.min||!lift.max)return result('unknown','lift-degenerate',counts);
 const lo=Math.max(ctx.lo,lift.min.a),hi=Math.min(ctx.hi,lift.max.a);
 if(lo>hi)return result('unknown','lift-boundary',counts);
 const a=clamp(ctx.target,lo,hi),c=liftWitness(ctx,lift,a),w=checkWitness(ctx,a,c);
 if(!w.ok)return result('unknown','lift-witness',counts);
 return result('feasible','lift-exact',counts,[lo,hi],a,c);
}
function exact(f){const ctx=prepare(f);return ctx.kind==='ok'?exactPrepared(ctx):result(ctx.kind,ctx.reason);}
// The outward normals of the weighted Minkowski sum are contained in
// the union of the two original convex polygons' outward normals for
// 0<alpha<1; endpoints still satisfy these valid support inequalities.
function supportRows(ctx){
 const rows=[];let evals=0;
 for(const poly of ctx.p)for(let i=0;i<poly.length;i++){
  const e=sub(poly[(i+1)%poly.length],poly[i]),l=norm(e);if(l===0)continue;
  const n=[e[1]/l,-e[0]/l],h1=Math.max(...ctx.p[0].map(p=>dot(n,p))),h2=Math.max(...ctx.p[1].map(p=>dot(n,p)));evals+=ctx.p[0].length+ctx.p[1].length;rows.push({h2,s:h1-h2});
 }
 return {rows,evals};
}
// Clip linear inequalities h2+alpha*s+slack >= 0. Uncertain small
// denominators or near-crossed endpoints go to the independent oracle.
function clip(ctx,rows,slack){
 let lo=ctx.lo,hi=ctx.hi,visited=0,uncertain=false;
 for(const {h2,s} of rows){
  visited++;const b=h2+slack,vl=b+s*lo,vh=b+s*hi;
  if(Math.max(vl,vh)<-ctx.tol*.001)return {kind:'empty',visited};
  if(Math.min(vl,vh)>=0)continue;
  if(Math.abs(s)<1e-12){uncertain=true;continue;}
  const a=-b/s;if(s>0)lo=Math.max(lo,a);else hi=Math.min(hi,a);
  if(lo>hi+ATOL)return {kind:'empty',visited};
  if(lo>hi)return {kind:'uncertain',visited};
 }
 return {kind:uncertain?'uncertain':'nonempty',lo,hi,visited};
}
// Reconstruct a pressure-pair witness at the selected alpha by a 2D
// pair-sum polygon fan. Independent from the lifted LP witness.
function pairWitness(ctx,a){
 const v=pairVertices(ctx,a),h=hull(v.map(x=>x.s));let c=null,best=0;
 const pick=s=>v.find(x=>x.s[0]===s[0]&&x.s[1]===s[1]);
 for(let i=1;i+1<h.length;i++){
  const x=h[0],y=h[i],z=h[i+1],e=sub(y,x),g=sub(z,x),d=mul(x,-1),den=cross(e,g);
  if(Math.abs(den)<=Math.max(best,ctx.tol*ctx.tol*.01))continue;
  const b=cross(d,g)/den,k=cross(e,d)/den,w=[1-b-k,b,k];
  if(Math.min(...w)<-ATOL)continue;
  const ps=[pick(x),pick(y),pick(z)];
  if(ps.some(x=>!x))continue;
  c=['p','q'].map(key=>ps.reduce((sum,q,j)=>add(sum,mul(q[key],w[j])),[0,0]));best=Math.abs(den);
 }
 return {c,pairs:v.length};
}
function pipeline(f,mode){
 if(mode===0)return {...exact(f),actualCalls:1};
 const ctx=prepare(f);
 if(ctx.kind!=='ok')return {...result(ctx.kind,ctx.reason),actualCalls:1};
 const s=supportRows(ctx),exp=clip(ctx,s.rows,4*ctx.tol);
 let counts={supportEvaluations:s.evals,inequalities:exp.visited};
 if(exp.kind==='empty')return {...result('empty','expanded-support-empty',counts),actualCalls:0};
 if(mode===2){
  const con=clip(ctx,s.rows,-4*ctx.tol);counts.inequalities+=con.visited;
  if(con.kind==='nonempty'){
   const q=clip(ctx,s.rows,0);counts.inequalities+=q.visited;
   if(q.kind==='nonempty'){
    const a=clamp(ctx.target,q.lo,q.hi),w=pairWitness(ctx,a);counts.pairVertices=w.pairs;
    if(checkWitness(ctx,a,w.c).ok)return {...result('feasible','support-interval',counts,[q.lo,q.hi],a,w.c),actualCalls:0};
   }
  }
 }
 const r=exactPrepared(ctx);
 return {...r,actualCalls:1,supportEvaluations:counts.supportEvaluations,inequalities:counts.inequalities,pairVertices:(counts.pairVertices??0)+r.pairVertices};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function rot(p,a){return [p[0]*Math.cos(a)-p[1]*Math.sin(a),p[0]*Math.sin(a)+p[1]*Math.cos(a)];}
function ellipse(c,rx,ry,n,yaw){return Array.from({length:n},(_,i)=>add(c,rot([rx*Math.cos(2*Math.PI*i/n),ry*Math.sin(2*Math.PI*i/n)],yaw)));}
const rect=(c,x,y)=>[[-x,-y],[x,-y],[x,y],[-x,y]].map(p=>add(p,c));
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,73457))>>>0),sep=.18+.08*r(),c1=[-sep,.025],c2=[sep,-.025],rx=.065+.02*r(),ry=.05+.02*r(),total=420+520*r(),yaw=(r()-.5)*6,shift=[(r()-.5)*4,(r()-.5)*4];
 let patches=[ellipse(c1,rx,ry,4+f.index%6,.3*r()),ellipse(c2,rx*.9,ry*1.1,4+(f.index+3)%6,-.3*r())],previous=.45+.1*r(),slew=3,dt=.2,lower=0,upper=1,target=.42+.16*r(),cap=[total,total],cop=add(mul(c1,.5),mul(c2,.5)),opts={};
 const center=a=>add(mul(c1,a),mul(c2,1-a));
 if(view===1){previous=.1;slew=.1;dt=.2;cop=center(.85);}
 if(view===2){cop=center(.85);target=.05;}
 if(view===3){cop=center(.15);target=.95;}
 if(view===4){cap=[.35*total,.4*total];}
 if(view===5){previous=.54;dt=0;cop=center(previous);target=.8;}
 if(view===6){previous=0;dt=0;cop=c2;target=.5;}
 if(view===7){previous=1;dt=0;cop=c1;target=.5;}
 if(view===8){opts.knownSlew=false;}
 if([9,10,12,14,16,17].includes(view)){
  // Analytic parallel facets and exact/near geometric boundary.
  patches=[rect([c1[0],0],rx,ry),rect([c2[0],0],rx,ry)];cop=[0,ry];
  if(view===10)cop=[0,ry+EPS*.2];
  if(view===12){cop=[0,.02];previous=.45;slew=.5;dt=.2;target=.9;}
  if(view===14){cop=[c2[0]+rx,0];previous=0;dt=0;target=.1;}
  if(view===16)cop=[0,ry-2*EPS];
  if(view===17)cop=[0,ry+2*EPS];
 }
 if(view===11){cop=[0,.8];}
 if(view===13){opts.knownCop=false;}
 if(view===15){cap=[.55*total,.72*total];previous=.4;slew=1;dt=.1;cop=center(.42);target=.92;}
 if(view===18)patches[0]=[[0,0],[0,0],[0,0]];
 if(view===19){cap=[.5*total,.5*total];cop=center(.5);target=.2;}
 const world=p=>add(rot(p,yaw),shift);
 return {patches:patches.map(x=>x.map(world)),cop:world(cop),total,previous,slew,dt,lower,upper,target,cap,...Object.fromEntries(flags.map(k=>[k,true])),...opts};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index))return {ok:false,loss:1e9};
 const rows=Array.from({length:20},(_,view)=>{
  const f=makeFixture(fixture,view),ctx=prepare(f),ref=exact(f),trial=pipeline(f,mode),both=ref.kind==='feasible'&&trial.kind==='feasible';
  const rangeError=both?Math.max(...ref.range.map((x,i)=>Math.abs(x-trial.range[i]))):ref.range===trial.range?0:1e9,selectedError=both?Math.abs(ref.selected-trial.selected):ref.selected===trial.selected?0:1e9;
  const witness=both?checkWitness(ctx,trial.selected,trial.witness):{ok:trial.witness===null,residual:0,loadViolation:0,patchViolation:0};
  return {view,oracle:ref.kind,trial:trial.kind,reason:trial.reason,rangeError,selectedError,witness,
   falseReject:Number(trial.kind==='empty'&&ref.kind!=='empty'),falsePass:Number(trial.kind==='feasible'&&ref.kind!=='feasible'),
   mismatch:Number(ref.kind!==trial.kind||rangeError>ATOL*20||selectedError>ATOL*20||!witness.ok),
   referenceTriples:ref.triples,triples:trial.triples,referencePairs:ref.pairVertices,pairs:trial.pairVertices,supportEvaluations:trial.supportEvaluations,inequalities:trial.inequalities,actualCalls:trial.actualCalls};
 });
 const sum=k=>rows.reduce((s,r)=>s+r[k],0);
 return {ok:sum('mismatch')===0,loss:sum('actualCalls')/rows.length,views:rows.length,exactCalls:sum('actualCalls'),savedCalls:rows.length-sum('actualCalls'),triples:sum('triples'),referenceTriples:sum('referenceTriples'),pairVertices:sum('pairs'),referencePairs:sum('referencePairs'),supportEvaluations:sum('supportEvaluations'),inequalities:sum('inequalities'),falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),maxRangeError:Math.max(...rows.map(x=>x.rangeError)),maxSelectedError:Math.max(...rows.map(x=>x.selectedError)),rows};
}
module.exports={evaluate,exact,pipeline,makeFixture,prepare,pairVertices,rangeHull,liftInterval,supportRows,clip,checkWitness,margin,hull};
