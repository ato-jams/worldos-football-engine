'use strict';
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict'),{load}=require('./checkpoint.cjs');
load(); // Verify pinned runtime.
const s=fs.readFileSync(require('node:path').join(__dirname,'runtime.js'),'utf8');
const expression=s.match(/const reward=([\s\S]+?);\n return \{spec,outcome:/)?.[1];
assert(expression);
function score(touches,guard=true,overrides={}){
 const self={advance:2,retreat:1,acquired:1,lost:0,touches},other={advance:0,retreat:0};
 return vm.runInNewContext(expression,{guard,self,other,actor:0,ownGoal:'goal_a',oppGoal:'goal_b',m:{outcome:'timeout',lastTouch:0},...overrides});
}
for(const n of [0,44,45,46,100,10000])assert.equal(score(n),3.05);
assert.equal(score(100,false),-100);
assert.equal(score(100,true,{m:{outcome:'goal_a',lastTouch:0}}),9.05);
assert.equal(score(100,true,{m:{outcome:'outside',lastTouch:0}}),2.05);
assert.equal(score(100,true,{self:{advance:2,retreat:1,acquired:0,lost:1,touches:100}}),-2.95);
console.log(JSON.stringify({touchRewardInvariant:true,thresholdRemoved:true,unchangedOtherRewards:true,invalidGuard:true}));
