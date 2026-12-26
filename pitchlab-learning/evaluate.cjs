'use strict';
const fs=require('node:fs'),{load}=require('./checkpoint.cjs');
const {ctx,messages,L}=load(),model=JSON.parse(fs.readFileSync(process.argv[2],'utf8'));
if(!L.valid(model)||model.generation<1)throw Error('Invalid checkpoint');
ctx.onmessage({data:{type:'evaluate',model}});
const e=messages.find(m=>m.type==='evaluation');
if(!e||messages.at(-1)?.type!=='done'||e.generation!==model.generation||!e.baseline.guard||!e.learned.guard||e.baseline.episodes!==8||e.learned.episodes!==8)throw Error('Holdout guard failed');
console.log(JSON.stringify({schema:1,fingerprint:model.fingerprint,generation:model.generation,baseline:e.baseline,learned:e.learned,adopted:false}));
