'use strict';
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict'),{load}=require('./checkpoint.cjs');
load();
const s=fs.readFileSync(require('node:path').join(__dirname,'runtime.js'),'utf8');
const expression=s.match(/const reward=([\s\S]+?);\n return \{spec,outcome:/)?.[1];assert(expression);
function score(self={},other={},guard=true,m={outcome:'timeout',lastTouch:0}){
 const zero={advance:0,retreat:0,acquired:0,lost:0,touches:100};
 return vm.runInNewContext(expression,{self:{...zero,...self},other:{...zero,...other},guard,m,actor:0,ownGoal:'goal_a',oppGoal:'goal_b'});
}
for(const d of [0,.25,1,2.3,10]){
 assert(Math.abs(score({},{advance:d})-(-.1*d))<1e-12);
 assert(Math.abs(score({},{retreat:d})-(.05*d))<1e-12);
 assert(Math.abs(score({advance:d})-(.05*d))<1e-12);
 assert(Math.abs(score({retreat:d})-(-.05*d))<1e-12);
}
assert.equal(score({acquired:1}),3);assert.equal(score({lost:1}),-3);
assert.equal(score({}, {},false),-100);
assert.equal(score({}, {},true,{outcome:'goal_a'}),6);
assert.equal(score({}, {},true,{outcome:'outside',lastTouch:0}),-1);
console.log(JSON.stringify({opponentAdvancePenaltyPerM:-.1,noDoubleCounting:true,otherRewardsUnchanged:true,invalidGuard:true}));
