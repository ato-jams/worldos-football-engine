'use strict';
const assert=require('node:assert/strict');
const a=require('./adapters/finite-impact-remainder.cjs');
const {batch}=require('./run.cjs');
const task=require('./fixtures/finite-impact-remainder.json');
function metrics(rows){let m={count:rows.length,supported:0,unknown:0,pathPass:0,falseAccept:0,falseReject:0,lostFeasibleReference:0,maxEndpointMm:0,maxPenetrationMm:0,maxMomentumError:0,maxAngularError:0,maxEnergyGain:0,ballSteps:0,strikes:0,pathEvaluations:0};for(const r of rows){assert.ok(r.ok,JSON.stringify(r));if(r.scope==='unknown'){m.unknown++;assert.equal(r.pathPass,null);continue;}m.supported++;m.pathPass+=Number(r.pathPass);m.falseAccept+=r.falseAccept;m.falseReject+=r.falseReject;m.lostFeasibleReference+=r.lostFeasibleReference;m.maxEndpointMm=Math.max(m.maxEndpointMm,r.maxEndpointError*1000);m.maxPenetrationMm=Math.max(m.maxPenetrationMm,-r.minimumGap*1000);m.maxMomentumError=Math.max(m.maxMomentumError,r.momentumError);m.maxAngularError=Math.max(m.maxAngularError,r.angularError);m.maxEnergyGain=Math.max(m.maxEnergyGain,r.energyGain);m.ballSteps+=r.ballSteps;m.strikes+=r.strikes;m.pathEvaluations+=r.pathEvaluations;}return m;}
const b=batch(task,a),t=b.trials[0];
assert.ok(t.eligible);
const result={trainBase:metrics(b.baseTrain.rows),trainCandidate:metrics(t.training.rows),holdoutBase:metrics(b.baseHoldout.rows),holdoutCandidate:metrics(t.holdout.rows)};
for(const k of ['trainCandidate','holdoutCandidate']){const r=result[k];assert.equal(r.pathPass,r.supported);assert.equal(r.falseAccept,0);assert.equal(r.falseReject,0);assert.ok(r.maxEndpointMm<1e-6);assert.ok(r.maxPenetrationMm<1e-6);}
for(const k of ['trainBase','holdoutBase']){assert.ok(result[k].maxEndpointMm>0.5);assert.ok(result[k].maxPenetrationMm>0.1);assert.ok(result[k].lostFeasibleReference>0);assert.equal(result[k].falseAccept,0);assert.equal(result[k].falseReject,0);}
for(const f of [...task.training,...task.holdout]){
 const r=a.evaluate(task.baseline,f),s=a.evaluate(t.profile,f);assert.deepEqual(a.evaluate(t.profile,f),s);
 if(r.scope==='unknown'||f.fraction===1||f.closing<=0)assert.equal(r.pathPass,s.pathPass);
}
console.log(JSON.stringify({meanLoss:[b.baseTrain.loss,t.training.loss,b.baseHoldout.loss,t.holdout.loss],...result},null,2));
