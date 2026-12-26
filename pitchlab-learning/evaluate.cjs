'use strict';
const fs=require('node:fs'),{load}=require('./checkpoint.cjs');
async function evaluate(file,driver=null){
const {ctx,messages,L}=driver||load(),model=JSON.parse(fs.readFileSync(file,'utf8'));
messages.length=0;
if(!L.valid(model)||model.generation<1)throw Error('Invalid checkpoint');
await ctx.onmessage({data:{type:'evaluate',model}});
const e=messages.find(m=>m.type==='evaluation');
if(!e||messages.at(-1)?.type!=='done'||e.generation!==model.generation||!e.baseline.guard||!e.learned.guard||e.baseline.episodes!==8||e.learned.episodes!==8)throw Error('Holdout guard failed');
return {schema:1,fingerprint:model.fingerprint,generation:model.generation,baseline:e.baseline,learned:e.learned,adopted:false};
}
if(require.main===module)evaluate(process.argv[2]).then(r=>console.log(JSON.stringify(r))).catch(e=>{console.error(e);process.exitCode=1});
module.exports={evaluate};
