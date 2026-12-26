'use strict';
const assert=require('node:assert/strict'),{load}=require('./checkpoint.cjs'),VISION=24,MOTOR=12,D=load().ctx.ControllerDuel;
const m=D.create({seed:4}),records=[[],[]],hist=new Map();
const policies=records.map((r,i)=>(obs,j,base)=>{
 assert.equal(j,i);assert.equal(obs.players[1-i].intent,null);
 const expected=hist.get(Math.max(0,obs.tick-VISION));
 assert.equal(obs.sensedTick,Math.max(0,obs.tick-VISION));
 assert.deepEqual([...obs.ball.p],expected.ball);
 assert.deepEqual([...obs.players[1-i].p],expected.players[1-i]);
 assert.deepEqual([...obs.players[i].p],hist.get(obs.tick).players[i]);
 r.push(obs.tick);return {...base,move:[i===0?1:-1,0],touch:0};
});
for(let t=0;t<121;t++){
 if(t%12===0)hist.set(t,{ball:[...m.ball.p],players:m.players.map(p=>[...p.p])});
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
