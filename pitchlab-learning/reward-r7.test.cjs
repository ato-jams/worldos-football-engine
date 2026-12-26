'use strict';
const A=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),{load}=require('./checkpoint.cjs');load();
const s=fs.readFileSync(require('node:path').join(__dirname,'runtime.js'),'utf8');
const trackTouches=vm.runInNewContext(s.slice(s.indexOf('function trackTouches('),s.indexOf('function episode('))+'\ntrackTouches');
const p=[{goal:1,p:[-1,0],command:{touch:0}},{goal:-1,p:[1,0],command:{touch:0}}];
const r=()=>[0,1].map(()=>({touches:0,shots:0,repeatTouches:0,goalSideFirst:0}));
let x=r(),t={previousTouch:null,holder:0,bonus:false};
const e=(actor,px,tick=0,u=.1)=>({actor,p:[px,0,0],tick,u});
trackTouches([e(0,0),e(0,2,1),e(0,3,2),e(1,0,3),e(1,-2,4)],0,p,0,t,x);
A.equal(x[0].repeatTouches,2);A.equal(x[0].goalSideFirst,1);A.equal(x[1].repeatTouches,1);A.equal(x[1].goalSideFirst,0);
// After possession transfer, bonus mirrors sign. Never grant it for a simultaneous group.
t.holder=1;t.bonus=false;
trackTouches([e(1,-2,5),e(1,-3,6),e(0,0,7),e(1,0,7),e(1,-3,8)],0,p,1,t,x);
A.equal(x[1].goalSideFirst,1);A.equal(x[1].repeatTouches,3);
const expression=s.match(/const reward=([\s\S]+?);\n return \{spec,outcome:/)[1];
const score=(self={},other={})=>require('node:vm').runInNewContext(expression,{self:{advance:0,retreat:0,acquired:0,lost:0,...self},other:{advance:0,retreat:0,acquired:0,lost:0,...other},guard:true,m:{outcome:'timeout'},actor:0,ownGoal:'goal_a',oppGoal:'goal_b'});
A.equal(score({repeatTouches:3}),0);A.equal(score({}, {repeatTouches:3}),-.05*3);A.equal(score({goalSideFirst:1}),.2);A.equal(score({}, {goalSideFirst:1}),0);
A.equal(score({acquired:1}),3);A.equal(score({lost:1}),-3);
console.log('R7 reward unit cases passed');
