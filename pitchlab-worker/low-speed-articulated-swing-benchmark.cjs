'use strict';
const {isDeepStrictEqual}=require('node:util');
const A=require('./adapters/low-speed-articulated-swing.cjs'),task=require('./fixtures/low-speed-articulated-swing.cjs');
const mean=xs=>xs.reduce((a,b)=>a+b,0)/xs.length;
let evaluations=0;
const rows=[];
for(let index=0;index<task.candidates.length;index++){
 const profile={...task.baseline,...task.candidates[index]},sets={};
 for(const [name,cases] of [['training',task.training],['holdout',task.holdout]]){
  const results=cases.map(f=>{const a=A.evaluate(profile,f),b=A.evaluate(structuredClone(profile),structuredClone(f));evaluations+=2;if(!isDeepStrictEqual(a,b))throw new Error(`nondeterministic ${index}/${f.id}`);return a});
  sets[name]={loss:mean(results.map(x=>x.loss)),supported:results.filter(x=>x.classification==='supported').length,rejected:results.filter(x=>x.classification==='rejected').length,unknown:results.filter(x=>x.classification==='unknown').length};
 }
 rows.push({index,profile,...sets});
}
rows.sort((a,b)=>a.training.loss-b.training.loss||a.index-b.index);
console.log(JSON.stringify({task:task.id,evaluations,candidates:task.candidates.length,training:task.training.length,holdout:task.holdout.length,best:rows[0]}));
