'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {batch}=require('./run.cjs'),{buildSummary,summaryText}=require('./summary.cjs');
const adapter={evaluate:(p,c)=>({ok:p.x!==c.rejectOn,loss:(p.x-c.target)**2,detail:[1,2,3]})};
const task={id:'summary-ci',evidence:'artificial',adapter:'adapters/test.cjs',baseline:{x:0},training:[{id:'t',target:6,rejectOn:1}],holdout:[{id:'h1',target:1},{id:'h2',target:7,rejectOn:3}],candidates:[{x:1},{x:2},{x:3},{x:4},{x:20}],batchSize:5,minImprovement:0.1,maxHoldoutRegression:0};
test('compact summary identity, distinct counts and each rejection reason match canonical report',()=>{
 const r=batch(task,adapter);r.sourceCommit='a'.repeat(40);const s=buildSummary(task,r,{workers:1});
 assert.equal(s.taskHash,r.taskHash);assert.equal(s.sourceCommit,r.sourceCommit);
 assert.equal(s.counts.candidates,5);assert.equal(s.counts.distinctProfileFixtureEvaluations,18);assert.equal(s.counts.determinismRepeatedAdapterCalls,36);
 assert.equal(s.counts.eligible,r.trials.filter(x=>x.eligible).length);assert.equal(s.bestIndex,r.best?.index??null);
 assert.deepEqual(s.candidates[0].trainingGuardFailures,['t']);assert.deepEqual(s.candidates[2].holdoutGuardFailures,['h2']);
 assert.ok(s.candidates[2].reasons.includes('individualHoldoutRegression'));
 assert.ok(s.candidates[4].reasons.includes('meanHoldoutRegression'));
 assert.ok(s.candidates[4].reasons.includes('minImprovement'));
 assert.ok(!JSON.stringify(s).includes('detail'));
 assert.ok(summaryText(s).includes('adapter calls'));
});
test('summary fails if eligibility diverges from underlying hard guards',()=>{
 const r=batch(task,adapter);r.sourceCommit='a'.repeat(40);r.trials[0].eligible=!r.trials[0].eligible;
 assert.throws(()=>buildSummary(task,r),/eligibility mismatch/);
});
