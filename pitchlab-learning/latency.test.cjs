'use strict';
const assert=require('node:assert/strict'),{load}=require('./checkpoint.cjs'),VISION=24,MOTOR=12,D=load().ctx.ControllerDuel;
const m=D.create({seed:4}),records=[[],[]],hist=new Map();
const policies=records.map((r,i)=>(obs,j,base)=>{
 assert.equal(j,i);assert.equal(obs.players[1-i].intent,null);
 const expected=hist.get(Math.max(0,obs.tick-VISION));
 assert.equal(obs.sensedTick,Math.max(0,obs.tick-VISION));
 const actual=hist.get(obs.tick);
 const g=actual.players.map(p=>Math.hypot(p[0]-actual.ball[0],p[1]-actual.ball[1]));
 const k=g[0]<=g[1]?0:1,holder=g[k]<.9&&g[1-k]-g[k]>.12&&actual.lastTouch===k&&Math.hypot(...actual.velocity.slice(0,2))<4.4?k:null;
 assert.equal(obs.ballTick,i===holder?obs.tick:obs.sensedTick);
 assert.deepEqual([...obs.ball.p],i===holder?actual.ball:expected.ball);
 assert.deepEqual([...obs.ball.v],expected.velocity);
 assert.deepEqual([...obs.players[1-i].p],expected.players[1-i]);
 assert.deepEqual([...obs.players[i].p],hist.get(obs.tick).players[i]);
 r.push(obs.tick);return {...base,move:[i===0?1:-1,0],touch:0};
});
for(let t=0;t<121;t++){
 if(t%12===0)hist.set(t,{ball:[...m.ball.p],velocity:[...m.ball.v],lastTouch:m.lastTouch,players:m.players.map(p=>[...p.p])});
 D.step(m,null,policies);
 for(let i=0;i<2;i++){
  const p=m.players[i];
  if(t<MOTOR){assert.equal(p.command.touch,0);assert.deepEqual([...p.command.move],[0,0]);}
  else{assert.equal(p.command.executeTick,Math.floor((t-MOTOR)/12)*12+MOTOR);assert.equal(p.command.executeTick-p.command.decisionTick,MOTOR);assert.equal(p.command.observedTick,Math.max(0,p.command.decisionTick-VISION));}
 }
}
assert.deepEqual(records[0],records[1]);
const run=reverse=>{const x=D.create({seed:4,reverse});while(x.outcome==='running')D.step(x);return JSON.stringify({ball:x.ball,players:x.players,events:x.events,outcome:x.outcome});};
assert.equal(run(true),run(false));
const manual=D.create({seed:4});for(let i=0;i<MOTOR+1;i++)D.step(manual,{move:[1,0],aim:[1,0],touch:.3});assert.equal(manual.players[0].command.kind,'手動操作');assert.equal(manual.players[0].command.executeTick,MOTOR);
console.log('PASS: shared historical vision, current proprioception, hidden intent, queued motor, manual parity, order invariance');

// Natural match: check current ball location exclusively for the actual holder,
// including changes of holder and non-possession despite a prior touch.
const counts={controlled:[0,0],delayed:0,looseAfterTouch:0,changed:0};
for(const seed of [4,5]){
const match=D.create({seed}),h=new Map();let previous=null;
const inspect=[0,1].map(i=>(obs,j,base)=>{
 const now=h.get(obs.tick),past=h.get(Math.max(0,obs.tick-VISION)),g=now.players.map(p=>Math.hypot(p[0]-now.ball[0],p[1]-now.ball[1])),k=g[0]<=g[1]?0:1;
 const owner=g[k]<.9&&g[1-k]-g[k]>.12&&now.lastTouch===k&&Math.hypot(...now.velocity.slice(0,2))<4.4?k:null;
 assert.equal(obs.ballTick,i===owner?obs.tick:past.tick);
 assert.deepEqual([...obs.ball.p],i===owner?now.ball:past.ball);
 assert.deepEqual([...obs.ball.v],past.velocity);
 assert.deepEqual([...obs.players[1-i].p],past.players[1-i]);
 if(i===owner){counts.controlled[i]++;if(previous!==null&&previous!==i)counts.changed++;previous=i;}
 else counts.delayed++;
 if(owner===null&&now.lastTouch!==null)counts.looseAfterTouch++;
 return base;
});
while(match.outcome==='running'){
 if(match.tick%12===0)h.set(match.tick,{tick:match.tick,ball:[...match.ball.p],velocity:[...match.ball.v],lastTouch:match.lastTouch,players:match.players.map(p=>[...p.p])});
 D.step(match,null,inspect);
}
}
assert(counts.controlled.every(n=>n>0)&&counts.delayed>0&&counts.looseAfterTouch>0);
console.log(JSON.stringify({holderOnly:true,positionOnly:true,...counts}));
