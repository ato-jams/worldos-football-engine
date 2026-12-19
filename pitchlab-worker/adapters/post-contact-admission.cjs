'use strict';
// Pure synthetic P08/P09/P10 admission state machine. No game runtime or human data.
const EPS=1e-8, g=9.81, norm=a=>Math.hypot(...a);
const sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const finite=Number.isFinite, v2=a=>Array.isArray(a)&&a.length===2&&a.every(x=>finite(x)&&Math.abs(x)<1e4);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const str=x=>typeof x==='string'&&x.length>0&&x.length<128;
const lex=(a,b)=>a<b?-1:a>b?1:0;
const serial=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const clone=x=>structuredClone(x), byId=(a,b)=>a.id<b.id?-1:a.id>b.id?1:0;
const validProfile=p=>p&&[0,1].includes(p.resume)&&[0,4,8,16].includes(p.cacheSlots);
const within=(n,a,b)=>finite(n)&&n>=a&&n<=b;
function supportMargin(p,feet,r){
 const a=feet[0],b=feet[1]??a,d=sub(b,a),d2=dot(d,d);
 const u=d2>EPS?clamp(dot(sub(p,a),d)/d2,0,1):0;
 return r-norm(sub(p,add(a,mul(d,u))));
}
// P08: ball translational impulse evidence only; no inverse foot torque or full collision proof.
function impulseEvidence(e){
 const vectors=['normal','ballPos','footPos','ballBefore','ballAfter','footBefore','impulse'];
 if(!e||!vectors.every(k=>v2(e[k]))||!within(e.mass,.2,1)||!within(e.mu,0,1.5)||!within(e.footR,.02,.3)||!within(e.ballR,.05,.3))return false;
 const n=e.normal,d=sub(e.ballPos,e.footPos),distance=norm(d),gap=distance-e.footR-e.ballR;
 const momentum=mul(sub(e.ballAfter,e.ballBefore),e.mass),jn=dot(e.impulse,n),jt=norm(sub(e.impulse,mul(n,jn)));
 return distance>EPS&&Math.abs(norm(n)-1)<=EPS&&norm(sub(mul(d,1/distance),n))<=EPS&&
 gap>=-.001-EPS&&gap<=.001+EPS&&dot(sub(e.ballBefore,e.footBefore),n)<-.01-EPS&&
 jn>.01+EPS&&jt<=e.mu*jn+EPS&&norm(sub(momentum,e.impulse))<=EPS;
}
// Actual support observation admission in a deliberately limited constant-height,
// equal circular foot-support patch model. Positive normal load requires grounded foot.
function recoveryEvidence(s){
 if(!s||s.complete!==true||s.flatHeight!==true||!v2(s.com)||!v2(s.ballPos)||!v2(s.ballV)||
 !within(s.mass,30,150)||!within(s.mu,0,1.5)||!within(s.patchR,.04,.4)||!within(s.footR,.02,.3)||!within(s.ballR,.05,.3)||
 !Array.isArray(s.feet)||s.feet.length!==2||!s.feet.every(f=>f&&typeof f==='object')||new Set(s.feet.map(f=>f.id)).size!==2)return {status:'unknown-support'};
 // Validate every foot's evidence first. Aggregate violations before classifying,
 // so a relabel/reorder cannot hide a second violation or change the verdict.
 if(!s.feet.every(f=>str(f.id)&&v2(f.pos)&&v2(f.shear)&&v2(f.slip)&&finite(f.N)&&finite(f.z)&&finite(f.vz)))return {status:'unknown-support'};
 let load=0,supportFault=false,ballFault=false;const active=[];
 for(const f of s.feet){
  supportFault||=f.N<0||f.z<-.001||norm(f.shear)>s.mu*Math.max(0,f.N)+EPS;
  load+=f.N;
  supportFault||=f.N>EPS&&(Math.abs(f.z)>.001||Math.abs(f.vz)>.01||norm(f.slip)>.01);
  if(f.N>1)active.push(f.pos);
  ballFault||=norm(sub(f.pos,s.ballPos))<s.footR+s.ballR+.015;
 }
 if(supportFault||!active.length||Math.abs(load-s.mass*g)>1e-5||supportMargin(s.com,active,s.patchR)<.015)return {status:'support-witness'};
 if(ballFault)return {status:'ball-not-separated'};
 return {status:'recovered',active};
}
// Exact Lipschitz distance interval bounds for synthetic one-step admission only.
// The test does not generate a trajectory or assert that a future contact occurred.
function optionProof(o,s,active,goal){
 if(!o||!str(o.id)||!v2(o.pressure)||!v2(o.foot)||!v2(o.velocity)||
 !within(o.error,0,.1)||!within(o.speedError,0,.5)||!within(o.duration,0,2)||
 !goal||!within(goal.maxSpeed,.1,8)||!within(goal.maxDuration,.05,2))return 'intrinsic-unknown';
 const ballAt=add(s.ballPos,mul(s.ballV,o.duration));
 const margins=[
  [supportMargin(o.pressure,active,s.patchR)-.015,o.error],
  [norm(sub(o.foot,ballAt))-s.footR-s.ballR-.015,o.error],
  [goal.maxSpeed-norm(o.velocity),o.speedError],
  [goal.maxDuration-o.duration,0]
 ];
 if(margins.some(([m,e])=>m+e < -EPS))return 'witness-rejected';
 if(margins.every(([m,e])=>m-e > EPS))return 'certified';
 return 'intrinsic-unknown';
}
function canonical(frame){
 const {events,options,support}=frame;
 return {...frame,events:events.slice().sort((a,b)=>byId(a,b)||lex(serial(a),serial(b))),
  options:options.slice().sort(byId),support:support?{...support,feet:Array.isArray(support.feet)?support.feet.slice().sort((a,b)=>lex(a?.id??'',b?.id??'')||lex(serial(a),serial(b))):support.feet}:support};
}
function processTrace(profile,fixture,oracle=false){
 if(!validProfile(profile)||!fixture||!Array.isArray(fixture.frames)||fixture.frames.length<1||fixture.frames.length>24)return null;
 let contact=null,contactCount=0,seen=new Map(),epoch=null,work=0,lastTick=-1;
 const rows=[];
 for(const raw of fixture.frames){
  if(!raw||!Number.isInteger(raw.tick)||raw.tick<=lastTick||!str(raw.revision)||!Number.isInteger(raw.expiry)||!within(raw.budget,1,32)||!Number.isInteger(raw.budget)||
   !Array.isArray(raw.events)||raw.events.length>8||!Array.isArray(raw.options)||raw.options.length>24||
   !raw.events.every(e=>e&&str(e.id)&&Number.isInteger(e.tick))||!raw.options.every(o=>o&&str(o.id))||
   new Set(raw.options.map(o=>o.id)).size!==raw.options.length)return null;
  lastTick=raw.tick;
  const f=canonical(raw),unique=new Map();let conflict=false;
  for(const e of f.events){
   const key=serial(e);
   if((seen.has(e.id)&&seen.get(e.id)!==key)||(unique.has(e.id)&&unique.get(e.id)!==key))conflict=true;
   unique.set(e.id,key);
  }
  const fresh=f.events.filter((e,i,a)=>e.tick===f.tick&&!seen.has(e.id)&&a.findIndex(x=>x.id===e.id)===i);
  const future=f.events.some(e=>e.tick>f.tick),unseenStale=f.events.some(e=>e.tick<f.tick&&!seen.has(e.id));
  let contactStatus=contact?'witnessed':'no-contact';
  if(f.complete!==true||conflict||future||unseenStale||fresh.length>1||(fresh.length===1&&!impulseEvidence(fresh[0]))){
   contactStatus='unknown-evidence';contact=null;epoch=null;
  }else if(fresh.length===1){
   const e=fresh[0];seen.set(e.id,serial(e));contact={id:e.id,tick:e.tick};contactCount++;contactStatus='witnessed';epoch=null;
  }
  const row={tick:f.tick,P08:contactStatus,P09:'not-entered',P10:'not-entered',contact:contact?.id??null,
   contactCount,proofCalls:0,witnesses:[],proofs:[],cursor:0,budget:f.budget,cacheEntries:0,keyChanged:false,priorCursor:0};
  if(!contact||contactStatus!=='witnessed'||f.tick<=contact.tick){rows.push(row);continue;}
  const recovery=recoveryEvidence(f.support);row.P09=recovery.status;
  if(recovery.status!=='recovered'||f.tick>f.expiry||!f.goal){
   if(recovery.status==='recovered')row.P10=f.tick>f.expiry?'unknown-expired':'unknown-goal';
   epoch=null;rows.push(row);continue;
  }
  // Full strict immutable signature. Deadline affects eligibility, and is included in key.
  const key=serial([contact,f.revision,f.expiry,f.support,f.goal,f.options]);
  if(epoch?.key!==key){epoch={key,cursor:0,proofs:[],memo:new Map()};row.keyChanged=true;}
  if(!profile.resume||oracle){epoch.cursor=0;epoch.proofs=[];}
  row.priorCursor=epoch.cursor;
  let calls=0;
  const cap=oracle?Infinity:f.budget;
  while(epoch.cursor<f.options.length){
   const option=f.options[epoch.cursor],{id,...proofInput}=option,proofKey=serial(proofInput);
   let verdict=profile.cacheSlots&&!oracle?epoch.memo.get(proofKey):undefined;
   if(verdict===undefined){
    if(calls>=cap)break;
    verdict=optionProof(option,f.support,recovery.active,f.goal);calls++;
    if(profile.cacheSlots&&!oracle){
     epoch.memo.set(proofKey,verdict);
     if(epoch.memo.size>profile.cacheSlots)epoch.memo.delete(epoch.memo.keys().next().value);
    }
   }
   epoch.proofs.push({id,verdict});epoch.cursor++;
  }
  row.proofCalls=calls;work+=calls;row.cursor=epoch.cursor;row.cacheEntries=epoch.memo.size;row.proofs=epoch.proofs.slice();
  // A feasible proof subset cannot yet authorize selection of the exact set.
  if(epoch.cursor<f.options.length)row.P10='unknown-budget';
  else if(!f.options.length)row.P10='unknown-empty-domain';
  else{
   const certified=epoch.proofs.filter(x=>x.verdict==='certified');
   row.witnesses=certified.map(x=>x.id);
   row.P10=certified.length?'certified':epoch.proofs.every(x=>x.verdict==='witness-rejected')?'rejected':'unknown-intrinsic';
  }
  rows.push(row);
 }
 return {rows,work,contactCount};
}
// Reverse arrival arrays and transform the entire plane, including vectors and physical
// observation data. Stable logical option IDs are not left/right technique names.
function transform(fixture,theta=0,shift=[0,0],mirror=false,reverse=false){
 const c=Math.cos(theta),s=Math.sin(theta),vf=v=>{const [x,y]=v,z=mirror?-y:y;return [c*x-s*z,s*x+c*z]},pt=v=>add(vf(v),shift);
 const f=clone(fixture);
 for(const r of f.frames){
  r.events=r.events.map(e=>{const q={...e};for(const k of ['normal','ballBefore','ballAfter','footBefore','impulse'])if(v2(q[k]))q[k]=vf(q[k]);for(const k of ['ballPos','footPos'])if(v2(q[k]))q[k]=pt(q[k]);return q});
  if(r.support){
   for(const k of ['com','ballPos'])if(v2(r.support[k]))r.support[k]=pt(r.support[k]);
   if(v2(r.support.ballV))r.support.ballV=vf(r.support.ballV);
   if(Array.isArray(r.support.feet))for(const foot of r.support.feet){if(!foot||typeof foot!=='object')continue;if(v2(foot.pos))foot.pos=pt(foot.pos);if(v2(foot.shear))foot.shear=vf(foot.shear);if(v2(foot.slip))foot.slip=vf(foot.slip);if(mirror)foot.id=foot.id==='left'?'right':foot.id==='right'?'left':foot.id;}
  }
  r.options=r.options.map(o=>({...o,pressure:v2(o.pressure)?pt(o.pressure):o.pressure,foot:v2(o.foot)?pt(o.foot):o.foot,velocity:v2(o.velocity)?vf(o.velocity):o.velocity}));
  if(reverse){r.events.reverse();r.options.reverse();if(Array.isArray(r.support?.feet))r.support.feet.reverse();}
 }
 return f;
}
function parity(a,b){
 return a&&b&&serial(a.rows)===serial(b.rows)&&a.work===b.work&&a.contactCount===b.contactCount;
}
function evaluate(profile,fixture){
 if(!Array.isArray(fixture?.frames))fixture=require('../fixtures/post-contact-admission.cjs').materialize(fixture);
 if(!fixture)return {ok:false,loss:1e6,reason:'invalid-input'};
 const trace=processTrace(profile,fixture),reference=processTrace({resume:0,cacheSlots:0},fixture,true);
 if(!trace||!reference)return {ok:false,loss:1e6,reason:'invalid-input'};
 const order=processTrace(profile,transform(fixture,0,[0,0],false,true));
 const mirror=processTrace(profile,transform(fixture,.731,[1.5,-.9],true,true));
 let unresolved=0,ok=parity(trace,order)&&parity(trace,mirror);
 for(let i=0;i<trace.rows.length;i++){
  const r=trace.rows[i],q=reference.rows[i];
  ok&&=r.P08===q.P08&&r.P09===q.P09&&r.contact===q.contact&&r.contactCount===q.contactCount&&r.proofCalls<=r.budget&&r.cacheEntries<=profile.cacheSlots&&(!r.keyChanged||r.priorCursor===0)&&r.proofs.length===r.cursor&&serial(r.proofs)===serial(q.proofs.slice(0,r.cursor));
  if(r.P10==='unknown-budget'){
   ok&&=q.P09==='recovered';
   if(q.P10==='certified'||q.P10==='rejected')unresolved++;
  }else ok&&=r.P10===q.P10&&serial(r.witnesses)===serial(q.witnesses);
 }
 const totalBudget=fixture.frames.reduce((s,f)=>s+f.budget,0);
 return {ok,loss:10*unresolved+trace.work/totalBudget,unresolved,proofCalls:trace.work,referenceCalls:reference.work,
  orderParity:parity(trace,order),mirrorParity:parity(trace,mirror),contactCount:trace.contactCount,rows:trace.rows};
}
module.exports={evaluate,processTrace,transform,impulseEvidence,recoveryEvidence,optionProof};
