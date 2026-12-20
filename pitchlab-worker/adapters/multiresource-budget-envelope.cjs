'use strict';

const {WORK_UNITS,WORK_KINDS,materialize,oraclePlan,ordered}=require('../fixtures/multiresource-budget-envelope.cjs');
const clone=structuredClone,SCHEMA='pitchlab-observed-work/v2';
const TOTAL_UNIT='unweighted heterogeneous primitive event count; never use as scalar budget, use per-kind only';
const COVERAGE=Object.freeze({
 measured:Object.freeze(['E.step','B.step','B.strike','mesh sample','generated pose sample','materialized candidate','sort input item','shadow lifecycle iteration']),
 unmeasured:Object.freeze(['structuredClone','copyState','object/array allocation','geometry helpers outside explicit samples','legacy planning outside goal-motion call graph']),
 note:'Only explicitly precharged, mutually named primitive units contribute to total. Calls are invocation telemetry and never contribute to total. totalUnit: unweighted heterogeneous primitive event count; never use as scalar budget, use per-kind only.'
});
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const deepFreeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))deepFreeze(v);Object.freeze(x);}return x;};
const hash=(text,seed=2166136261)=>{let h=seed>>>0;for(let i=0;i<text.length;i++){h^=text.charCodeAt(i);h=Math.imul(h,16777619)>>>0;}return h>>>0;};
const hex=n=>(n>>>0).toString(16).padStart(8,'0');
const emptyWork=()=>Object.fromEntries(WORK_KINDS.map(k=>[k,0]));
const validProfile=p=>p&&['perKind','phaseReserve','resume','recursiveBound','precharge'].every(k=>[0,1].includes(p[k]));

function createLedger(trace,maxEntries){
 return {schemaVersion:SCHEMA,mode:'observe',trace,maxEntries,totalUnit:TOTAL_UNIT,units:{...WORK_UNITS},coverage:clone(COVERAGE),calls:{},work:{},total:0,
  firstTick:null,lastTick:null,traceComplete:trace,droppedEntries:0,rollingDigest:'811c9dc5',entries:[],nextOrder:0,nextSpan:1};
}
function record(ledger,context,bucket,kind,amount=1){
 const tick=Number.isFinite(context.tick)?context.tick:null;
 if(tick!==null){ledger.firstTick=ledger.firstTick===null?tick:Math.min(ledger.firstTick,tick);ledger.lastTick=ledger.lastTick===null?tick:Math.max(ledger.lastTick,tick);}
 ledger[bucket][kind]=(ledger[bucket][kind]??0)+amount;if(bucket==='work')ledger.total+=amount;
 const event={order:ledger.nextOrder++,bucket,kind,amount,tick,span:context.span??null,parentSpan:context.parentSpan??null,scopeKind:context.scopeKind??null,phase:context.phase??'live',auditDepth:context.auditDepth??0};
 ledger.rollingDigest=hex(hash(JSON.stringify(event),parseInt(ledger.rollingDigest,16)));
 if(ledger.trace){if(ledger.entries.length<ledger.maxEntries)ledger.entries.push(event);else{ledger.droppedEntries++;ledger.traceComplete=false;}}
}
function snapshot(ledger){
 const aggregateHash=hex(hash(JSON.stringify({schemaVersion:ledger.schemaVersion,totalUnit:ledger.totalUnit,units:ledger.units,coverage:ledger.coverage,calls:ledger.calls,work:ledger.work,total:ledger.total,firstTick:ledger.firstTick,lastTick:ledger.lastTick,rollingDigest:ledger.rollingDigest})));
 const out={schemaVersion:ledger.schemaVersion,mode:ledger.mode,trace:ledger.trace,maxEntries:ledger.maxEntries,totalUnit:ledger.totalUnit,units:ledger.units,coverage:ledger.coverage,
  calls:ledger.calls,work:ledger.work,total:ledger.total,firstTick:ledger.firstTick,lastTick:ledger.lastTick,traceComplete:ledger.traceComplete,droppedEntries:ledger.droppedEntries,
  rollingDigest:ledger.rollingDigest,entries:ledger.entries,aggregateHash};
 return deepFreeze(clone(out));
}

function candidatePlan(roots){
 const out=[];
 function visit(node,path,callDepth){
  if(node.type==='unknown'){out.push({type:'unknown',id:node.id,path,callDepth});return;}
  if(node.type==='work'){out.push({type:'work',id:node.id,kind:node.kind,amount:node.amount,path,callDepth,optional:node.optional,final:node.final,outcome:node.outcome});return;}
  const depth=callDepth+1;out.push({type:'call',id:node.id,kind:node.kind,path,callDepth:depth});
  for(const [i,child] of ordered(node.children).entries())visit(child,`${path}/${i}:${child.id}`,depth);
  out.push({type:'exit',id:node.id,kind:node.kind,path,callDepth:depth,outcome:node.outcome});
 }
 for(const [i,root] of ordered(roots).entries())visit(root,`root/${i}:${root.id}`,0);
 return out;
}
const addCredits=(credits,frame)=>{for(const kind of WORK_KINDS)credits[kind]+=frame.work[kind]??0;};
const poolOf=credits=>WORK_KINDS.reduce((n,k)=>n+credits[k],0);
const reserveOf=reserve=>WORK_KINDS.reduce((n,k)=>n+(reserve[k]??0),0);
function affordable(credits,q,reserve,profile){
 if(profile.perKind)return credits[q.kind]>=q.amount+(q.final?0:(reserve[q.kind]??0));
 return poolOf(credits)>=q.amount+(q.final?0:reserveOf(reserve));
}
function debit(credits,q,profile){
 if(profile.perKind){credits[q.kind]-=q.amount;return;}
 let left=q.amount;for(const kind of WORK_KINDS){const take=Math.min(left,credits[kind]);credits[kind]-=take;left-=take;if(!left)break;}
}
function outcome(q,state){
 if(q.outcome==='reject')return ['rejected','reject'];
 if(q.outcome==='exception')return ['exception','exception'];
 if(q.outcome==='early')return ['early-return','early'];
 if(q.outcome==='final')return ['admitted','finalized'];
 return null;
}

function execute(profile,fixture){
 if(!validProfile(profile)||!fixture)return null;
 const plan=candidatePlan(fixture.roots),ledger=createLedger(fixture.frames[0].trace,fixture.frames[0].maxEntries),shared=emptyWork(),rows=[];
 let cursor=0,terminal=null;
 for(const [frameIndex,frame] of fixture.frames.entries()){
  const credits=profile.resume?shared:emptyWork();addCredits(credits,frame);if(!profile.resume)cursor=0;
  const skipped=[],beforeCalls={...ledger.calls},beforeWork={...ledger.work};let status='unknown-budget',reason='budget';
  while(cursor<plan.length){
   const q=plan[cursor],context={tick:frameIndex,span:q.path,parentSpan:q.path.includes('/')?q.path.slice(0,q.path.lastIndexOf('/')):null,scopeKind:q.kind??'unknown',phase:'live',auditDepth:q.callDepth};
   if(q.type==='unknown'){terminal='unknown';status=terminal;reason='unobservable-capability';break;}
   if(profile.recursiveBound&&q.callDepth>frame.maxCallDepth){terminal='unknown';status=terminal;reason='recursive-bound';break;}
   if(q.type==='call'){record(ledger,context,'calls',q.kind);cursor++;continue;}
   if(q.type==='exit'){
    cursor++;const end=outcome(q);if(end){[terminal,reason]=end;status=terminal;break;}continue;
   }
   const reserve=profile.phaseReserve?frame.reserve:emptyWork();
   if(q.optional&&profile.phaseReserve&&!affordable(credits,q,reserve,profile)){skipped.push(q.kind);cursor++;continue;}
   const can=affordable(credits,q,reserve,profile);
   if(profile.precharge){if(!can){status='unknown-budget';reason='work-budget';break;}debit(credits,q,profile);record(ledger,context,'work',q.kind,q.amount);}
   else{record(ledger,context,'work',q.kind,q.amount);if(!can){status='unknown-budget';reason='postcharge-overrun';break;}debit(credits,q,profile);}
   cursor++;const end=outcome(q);if(end){[terminal,reason]=end;status=terminal;break;}
  }
  if(cursor>=plan.length&&!terminal){terminal='admitted';status=terminal;reason='complete';}
  const delta=(now,before)=>Object.fromEntries(Object.entries(now).map(([k,v])=>[k,v-(before[k]??0)]).filter(([,v])=>v));
  rows.push({frame:frameIndex,status,reason,cursor,calls:delta(ledger.calls,beforeCalls),work:delta(ledger.work,beforeWork),skipped,remaining:{...credits}});
  if(terminal)break;
 }
 const published=snapshot(ledger),before=stable(published);ledger.calls.mutation=1;ledger.work['body-step']=(ledger.work['body-step']??0)+1;
 const detached=stable(published)===before&&Object.isFrozen(published)&&Object.isFrozen(published.calls)&&Object.isFrozen(published.work)&&Object.isFrozen(published.entries)&&published.entries.every(Object.isFrozen);
 return {snapshot:published,status:terminal??rows.at(-1)?.status??'unknown-budget',cursor,rows,detached};
}

function reference(fixture){
 const recipe={id:fixture.id,split:fixture.split,seed:fixture.seed,index:fixture.index},plan=oraclePlan(recipe,fixture.view),credits=emptyWork(),calls={},work={},rows=[];
 let cursor=0,terminal=null;
 for(const [frameIndex,frame] of fixture.frames.entries()){
  addCredits(credits,frame);const frameCalls={},frameWork={},skipped=[];let status='unknown-budget',reason='work-budget';
  while(cursor<plan.length){
   const q=plan[cursor];
   if(q.type==='unknown'){terminal='unknown';status=terminal;reason='unobservable-capability';break;}
   if(q.callDepth>frame.maxCallDepth){terminal='unknown';status=terminal;reason='recursive-bound';break;}
   if(q.type==='call'){calls[q.kind]=(calls[q.kind]??0)+1;frameCalls[q.kind]=(frameCalls[q.kind]??0)+1;cursor++;continue;}
   if(q.type==='exit'){cursor++;const end=outcome(q);if(end){[terminal,reason]=end;status=terminal;break;}continue;}
   const need=q.amount+(q.final?0:(frame.reserve[q.kind]??0));
   if(q.optional&&credits[q.kind]<need){skipped.push(q.kind);cursor++;continue;}
   if(credits[q.kind]<need){status='unknown-budget';reason='work-budget';break;}
   credits[q.kind]-=q.amount;work[q.kind]=(work[q.kind]??0)+q.amount;frameWork[q.kind]=(frameWork[q.kind]??0)+q.amount;cursor++;
   const end=outcome(q);if(end){[terminal,reason]=end;status=terminal;break;}
  }
  if(cursor>=plan.length&&!terminal){terminal='admitted';status=terminal;reason='complete';}
  rows.push({frame:frameIndex,status,reason,cursor,calls:frameCalls,work:frameWork,skipped,remaining:{...credits}});if(terminal)break;
 }
 return deepFreeze(clone({status:terminal??rows.at(-1)?.status??'unknown-budget',cursor,calls,work,total:Object.values(work).reduce((a,b)=>a+b,0),rows}));
}

function schemaValid(q){
 if(!q||q.schemaVersion!==SCHEMA||q.mode!=='observe'||q.totalUnit!==TOTAL_UNIT||stable(q.units)!==stable(WORK_UNITS)||stable(q.coverage)!==stable(COVERAGE))return false;
 if(!Object.isFrozen(q)||!Object.isFrozen(q.calls)||!Object.isFrozen(q.work)||!Object.isFrozen(q.entries)||q.entries.length>q.maxEntries)return false;
 if(Object.keys(q.work).some(k=>!WORK_KINDS.includes(k))||Object.keys(q.calls).some(k=>WORK_KINDS.includes(k)))return false;
 if(Object.values(q.work).reduce((a,b)=>a+b,0)!==q.total||q.entries.some(e=>!['calls','work'].includes(e.bucket)||!Number.isSafeInteger(e.amount)||e.amount<1))return false;
 if(q.trace&&q.traceComplete!==(q.droppedEntries===0))return false;
 if(!/^[0-9a-f]{8}$/.test(q.rollingDigest)||!/^[0-9a-f]{8}$/.test(q.aggregateHash))return false;
 return true;
}
const aggregateView=(x,status,cursor,rows)=>({status,cursor,calls:x.calls,work:x.work,total:x.total,rows});
function distance(a,b){
 let loss=0;if(a.status!==b.status)loss+=20;if(a.cursor!==b.cursor)loss+=5;
 for(const key of ['calls','work']){const keys=new Set([...Object.keys(a[key]),...Object.keys(b[key])]);for(const k of keys)loss+=Math.abs((a[key][k]??0)-(b[key][k]??0));}
 if(a.total!==b.total)loss+=Math.abs(a.total-b.total);
 if(stable(a.rows)!==stable(b.rows))loss+=10;
 return loss;
}
function evaluate(profile,recipe){
 if(!validProfile(profile)||!recipe)return {ok:false,loss:1e6,reason:'invalid-input'};
 const input=stable(recipe),views=[],wants=[];let loss=0;
 for(let view=0;view<5;view++){
  const fixture=materialize(recipe,view),before=stable(fixture),actual=execute(profile,fixture),want=reference(fixture),got=aggregateView(actual.snapshot,actual.status,actual.cursor,actual.rows);
  views.push(got);wants.push(want);loss+=distance(got,want);if(!schemaValid(actual.snapshot))loss+=50;if(!actual.detached)loss+=20;if(stable(fixture)!==before)loss+=20;
 }
 const parity=stable(views)===stable(Array(5).fill(views[0]));if(!parity)loss+=20;
 const first=views[0],firstFixture=materialize(recipe,0),firstRun=execute(profile,firstFixture);
 return {ok:stable(recipe)===input,loss,reason:loss?'contract-violation':'ok',views:5,parity,detached:firstRun.detached,schemaValid:schemaValid(firstRun.snapshot),status:first.status,cursor:first.cursor,calls:first.calls,work:first.work,total:first.total,rows:first.rows,snapshot:firstRun.snapshot};
}

module.exports={evaluate,execute,reference,schemaValid,aggregateView,validProfile,SCHEMA,TOTAL_UNIT,COVERAGE};
