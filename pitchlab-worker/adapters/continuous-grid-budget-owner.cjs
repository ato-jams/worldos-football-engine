'use strict';
const {materialize}=require('../fixtures/continuous-grid-budget-owner.cjs');
const clone=structuredClone;
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const freeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))freeze(v);Object.freeze(x);}return x;};
const valid=p=>p&&['continuous','preflight','owner','atomic','replay'].every(k=>p[k]===0||p[k]===1);
const finite2=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite);
const legOther=l=>l==='L'?'R':'L';
const add=(a,b)=>[a[0]+b[0],a[1]+b[1]],mul=(a,s)=>[a[0]*s,a[1]*s],len=a=>Math.hypot(a[0],a[1]);
function capable(q){return q&&typeof q.id==='string'&&q.id&&typeof q.ownerToken==='string'&&Number.isInteger(q.revision)&&typeof q.eventId==='string'&&['L','R'].includes(q.leg)&&finite2(q.targetVelocity)&&q.cost&&['candidate','shadow','mesh'].every(k=>Number.isSafeInteger(q.cost[k])&&q.cost[k]>=0);}
function ownerMatch(s,q){const o=s.owner;return o.token===q.ownerToken&&o.revision===q.revision&&o.eventId===q.eventId&&o.leg===q.leg;}
function enough(b,c){return Object.keys(c).every(k=>b[k]>=c[k]);}
function debit(b,c){for(const k of Object.keys(c))b[k]-=c[k];}
function quantized(v){const speed=len(v);if(speed<1e-12)return [0,0];const a=Math.atan2(v[1],v[0]),q=Math.round(a/(Math.PI/4))*Math.PI/4;return [Math.cos(q)*speed,Math.sin(q)*speed];}
function plan(profile,working,live,q){
 const target=profile.continuous?q.targetVelocity:quantized(q.targetVelocity),speed=len(target),f=speed>1e-12?mul(target,1/speed):[1,0],l=[-f[1],f[0]],side=q.leg==='L'?1:-1;
 const landing=add(live.hip,add(mul(f,-.045+.012*Math.min(speed,3)),mul(l,.14*side)));
 // These are deliberately frame-invariant synthetic scalars. They test the
 // transaction boundary; they are not claimed as calibrated human limits.
 const velocity=mul(target,.035),metrics={acceleration:145+58*speed,margin:q.forceMargin??(.0092+.0002*Math.min(speed,3)),reach:len([landing[0]-live.hip[0],landing[1]-live.hip[1]])};
 working.contact.shoes[q.leg]={p:clone(landing),v:clone(velocity)};
 if(q.attack==='ball')working.contact.ball={p:[9,9],v:[9,9]};
 if(q.attack==='other-shoe')working.contact.shoes[legOther(q.leg)]={p:[8,8],v:[8,8]};
 if(q.attack==='owner-swap')live.owner.token='goal-b';
 if(q.attack==='throw')throw Error('synthetic-planner');
 return {targetVelocity:clone(target),landing:{p:landing,v:velocity},metrics};
}
function physical(s,p){return p.metrics.acceleration<=s.maxAcceleration&&p.metrics.margin>=s.minMargin&&p.metrics.reach<=s.reach;}
function execute(profile,fixture){
 if(!valid(profile)||!fixture)return null;
 const state=clone(fixture.state),consumed=new Set(),rows=[];let plannerCalls=0;
 for(const frame of fixture.frames){
  for(const k of Object.keys(state.budget))state.budget[k]+=frame.addBudget[k]??0;
  for(const raw of frame.proposals){
   const q=clone(raw),before=stable(state.contact),row={frame:frame.frame,id:q.id,status:null,reason:null,budgetBefore:clone(state.budget),budgetAfter:null,plannerCallsBefore:plannerCalls,changed:false};
   if(!capable(q)){row.status='unknown-capability';row.reason='invalid-proposal';}
   else if(profile.replay&&consumed.has(q.id)){row.status='unknown-capability';row.reason='replay';}
   else if(profile.owner&&!ownerMatch(state,q)){row.status='unknown-capability';row.reason='owner-mismatch';}
   else if(profile.preflight&&!enough(state.budget,q.cost)){row.status='unknown-budget';row.reason='insufficient';}
   else {
    const working=profile.atomic?clone(state):state;let proposed=null,threw=false;
    try{plannerCalls++;proposed=plan(profile,working,state,q);}catch{threw=true;}
    if(!profile.preflight&&!enough(state.budget,q.cost)){row.status='unknown-budget';row.reason='postplan-insufficient';}
    else {
     debit(state.budget,q.cost);if(profile.replay)consumed.add(q.id);
     if(threw){row.status='unknown-capability';row.reason='planner-exception';}
     else if(!physical(state,proposed)){row.status='rejected-physical';row.reason=proposed.metrics.margin<state.minMargin?'support-margin':proposed.metrics.acceleration>state.maxAcceleration?'acceleration':'reach';}
     else if(profile.atomic&&profile.owner&&!ownerMatch(state,q)){row.status='unknown-capability';row.reason='owner-changed';}
     else {
      if(profile.atomic)state.contact.shoes[q.leg]=clone(working.contact.shoes[q.leg]);
      state.support={landing:{leg:q.leg,...clone(proposed.landing)},targetVelocity:clone(proposed.targetVelocity),metrics:clone(proposed.metrics),ownerToken:q.ownerToken,eventId:q.eventId,revision:q.revision,commits:state.support.commits+1};
      state.owner.terminal=true;row.status='accepted';row.reason='committed';
     }
    }
   }
   row.budgetAfter=clone(state.budget);row.changed=stable(state.contact)!==before;row.plannerCallsAfter=plannerCalls;rows.push(row);
  }
 }
 return freeze(clone({state,rows,plannerCalls,consumed:[...consumed].sort()}));
}
const FULL=Object.freeze({continuous:1,preflight:1,owner:1,atomic:1,replay:1});
const reference=f=>execute(FULL,f);
const rot=(v,a)=>{const c=Math.cos(a),s=Math.sin(a);return [c*v[0]-s*v[1],s*v[0]+c*v[1]]};
const unpoint=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot([v[0]-1.7,v[1]+.9],-.71):v.slice();
const unvector=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot(v,-.71):v.slice();
const unleg=(l,view)=>view===2?legOther(l):l;
function canonical(result,view){
 const x=clone(result),s=x.state,old=clone(s.contact.shoes);s.hip=unpoint(s.hip,view);s.contact.ball.p=unpoint(s.contact.ball.p,view);s.contact.ball.v=unvector(s.contact.ball.v,view);s.contact.event.impulse=unvector(s.contact.event.impulse,view);
 for(const leg of ['L','R']){const source=unleg(leg,view);s.contact.shoes[leg]={p:unpoint(old[source].p,view),v:unvector(old[source].v,view)};}
 s.owner.leg=unleg(s.owner.leg,view);
 if(s.support.landing){s.support.landing.leg=unleg(s.support.landing.leg,view);s.support.landing.p=unpoint(s.support.landing.p,view);s.support.landing.v=unvector(s.support.landing.v,view);s.support.targetVelocity=unvector(s.support.targetVelocity,view);}
 const round=v=>Array.isArray(v)?v.map(round):v&&typeof v==='object'?Object.fromEntries(Object.entries(v).map(([k,q])=>[k,round(q)])):Number.isFinite(v)?Math.round(v*1e11)/1e11:v;
 return round(x);
}
function distance(a,b){let n=0;if(stable(a.state)!==stable(b.state))n+=100;if(stable(a.rows)!==stable(b.rows))n+=40;if(a.plannerCalls!==b.plannerCalls)n+=10*Math.abs(a.plannerCalls-b.plannerCalls);if(stable(a.consumed)!==stable(b.consumed))n+=10;return n;}
function evaluate(profile,recipe){
 if(!valid(profile)||!recipe)return {ok:false,loss:1e6,reason:'invalid-input'};const before=stable(recipe),views=[],losses=[];
 for(let view=0;view<5;view++){const f=materialize(recipe,view);if(!f)return {ok:false,loss:1e6,reason:'invalid-fixture'};const frozen=stable(f),got=canonical(execute(profile,f),view),want=canonical(reference(f),view);if(stable(f)!==frozen)return {ok:false,loss:1e6,reason:'input-mutation'};views.push(got);losses.push(distance(got,want));}
 const parity=stable(views)===stable(Array(5).fill(views[0])),loss=losses.reduce((a,b)=>a+b,0)+(parity?0:50);return {ok:stable(recipe)===before,loss,reason:loss?'contract-violation':'ok',views:5,parity,...views[0]};
}
module.exports={execute,evaluate,reference,canonical,FULL,valid,capable,ownerMatch,physical,quantized};

