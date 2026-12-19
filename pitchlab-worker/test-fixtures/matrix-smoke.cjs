'use strict';
// CI-only arithmetic fixture. This is never an approved queue task or a
// development candidate count. Replace checkout-local queue, never git push.
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {batch,sourceCommit}=require('../run.cjs');
const base=path.resolve(__dirname,'..'),file=path.join(base,'queue.json'),adapter=path.join(base,'adapters/ci-matrix-fixture.cjs');
const task={id:'matrix-ci-only',evidence:'Artificial CI plumbing test only',adapter:'adapters/ci-matrix-fixture.cjs',baseline:{x:0},training:[{id:'train',target:4}],holdout:[{id:'hold',target:3}],candidates:[{x:1},{x:2},{x:3},{x:4},{x:5},{x:6}],batchSize:6,matrixShards:2,minImprovement:0.1,maxHoldoutRegression:0};
if(process.argv[2]==='setup'){
 fs.mkdirSync(path.dirname(adapter),{recursive:true});
 fs.copyFileSync(path.join(__dirname,'parallel-adapter.cjs'),adapter);
 fs.writeFileSync(file,JSON.stringify({schema:1,tasks:[task]}));
}else if(process.argv[2]==='verify'){
 const expected=batch(task,require(adapter));expected.sourceCommit=sourceCommit();
 assert.deepEqual(JSON.parse(fs.readFileSync('pitchlab-worker-results/report.json')),expected);
 const summary=JSON.parse(fs.readFileSync('pitchlab-worker-results/summary.json'));
 assert.deepEqual(summary,require('../summary.cjs').buildSummary(task,expected,{mode:'matrix',shards:2,ranges:[{start:0,end:3},{start:3,end:6}]}));
 console.log('Canonical matrix report == serial baseline/candidate/guard/selection report; exactly 6 distinct CI fixture candidates.');
}else{throw Error('unknown test command');}
