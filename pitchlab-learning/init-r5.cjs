'use strict';
// Warm-start weights only; the previous environment's counters and scores stay on its state branch.
const fs=require('node:fs'),{load}=require('./checkpoint.cjs');
const previous='b21e6b96e004b842c68cba24';
function initialize(oldPath,newPath){
 const {L}=load(),s=JSON.parse(fs.readFileSync(oldPath,'utf8')),old=s.model,e=s.evaluation;
 if(s.schema!==1||!old||old.schema!==1||old.fingerprint!==previous||
 !Number.isSafeInteger(old.generation)||old.generation<1||
 !Number.isSafeInteger(old.totalEpisodes)||old.totalEpisodes<1||old.last?.guard!==true||
 !Number.isFinite(old.last.reward)||e?.schema!==1||e.fingerprint!==previous||e.generation!==old.generation||
 e.adopted!==false||e.baseline?.guard!==true||e.learned?.guard!==true||
 e.baseline?.episodes!==8||e.learned?.episodes!==8)throw Error('Invalid source snapshot');
 const m={...L.initial(),weights:old.weights,initializedFrom:{fingerprint:previous,generation:old.generation,totalEpisodes:old.totalEpisodes,runId:s.runId||null}};
 if(!L.valid(m))throw Error('Invalid inherited weights');
 fs.writeFileSync(newPath,JSON.stringify(m)+'\n',{flag:'wx'});
 console.log(JSON.stringify({initializedFrom:m.initializedFrom,generation:0,fingerprint:m.fingerprint}));
}
if(require.main===module)initialize(process.argv[2],process.argv[3]);
module.exports={initialize};
