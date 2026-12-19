'use strict';
// Compact readback for human/agent triage. The complete canonical report
// remains the sole basis for audit; summary never substitutes physical rows.
function buildSummary(task,result,execution){
 if(result.task!==task.id||typeof result.sourceCommit!=='string')throw Error('summary/report identity mismatch');
 const reasons={trainingGuard:0,holdoutGuard:0,minImprovement:0,meanHoldoutRegression:0,individualHoldoutRegression:0};
 const candidates=result.trials.map(t=>{
  const deviations=t.holdout.rows.map((r,i)=>({id:r.id,lossDelta:r.loss-result.baseHoldout.rows[i].loss}));
  const worst=deviations.reduce((a,b)=>b.lossDelta>a.lossDelta?b:a);
  const failing=[];
  if(!t.training.ok)failing.push('trainingGuard');
  if(!t.holdout.ok)failing.push('holdoutGuard');
  if(t.delta<task.minImprovement)failing.push('minImprovement');
  if(t.heldDelta>task.maxHoldoutRegression)failing.push('meanHoldoutRegression');
  if(worst.lossDelta>task.maxHoldoutRegression)failing.push('individualHoldoutRegression');
  if(t.eligible!==(failing.length===0))throw Error('summary eligibility mismatch');
  for(const reason of failing)reasons[reason]++;
  return {index:t.index,profile:t.profile,trainLoss:t.training.loss,holdoutLoss:t.holdout.loss,
   improvement:t.delta,holdoutRegression:t.heldDelta,worstHoldout:worst,
   eligible:t.eligible,reasons:failing,trainingGuardFailures:t.training.rows.filter(r=>!r.ok).map(r=>r.id),
   holdoutGuardFailures:t.holdout.rows.filter(r=>!r.ok).map(r=>r.id)};
 });
 const n=candidates.length,fixtureCount=task.training.length+task.holdout.length;
 return {schema:1,task:result.task,sourceCommit:result.sourceCommit,taskHash:result.taskHash,
  start:result.start,end:result.end,next:result.next,baseline:{trainLoss:result.baseTrain.loss,holdoutLoss:result.baseHoldout.loss},
  limits:{minImprovement:task.minImprovement,maxHoldoutRegression:task.maxHoldoutRegression},
  counts:{candidates:n,eligible:candidates.filter(x=>x.eligible).length,trainingFixtures:task.training.length,holdoutFixtures:task.holdout.length,
   distinctProfileFixtureEvaluations:(n+1)*fixtureCount,determinismRepeatedAdapterCalls:2*(n+1)*fixtureCount,reasonCounts:reasons},
  bestIndex:result.best?.index??null,candidates,execution:execution??null,
  classification:result.classification,fullReport:'report.json'};
}
function summaryText(s){
 // task id is restricted by validation; no untrusted evidence/fixture text
 // inserted into the GitHub Markdown. Indexes and losses are numeric.
 const row=c=>`| ${c.index} | ${c.trainLoss} | ${c.holdoutLoss} | ${c.improvement} | ${c.eligible?'yes':'no'} | ${c.reasons.join(', ')||'—'} |`;
 return [
  '## PitchLab independent worker: '+s.task,
  '',
  'Source: `'+s.sourceCommit+'` · task hash: `'+s.taskHash+'`',
  `Candidates [${s.start}, ${s.end}): ${s.counts.candidates}; eligible: ${s.counts.eligible}; best index: ${s.bestIndex??'none'}.`,
  `Training / holdout fixtures: ${s.counts.trainingFixtures} / ${s.counts.holdoutFixtures}; profile-fixture pairs (incl. baseline): ${s.counts.distinctProfileFixtureEvaluations}; adapter calls (incl. deterministic repeat): ${s.counts.determinismRepeatedAdapterCalls}.`,
  `Baseline loss: ${s.baseline.trainLoss} / ${s.baseline.holdoutLoss}.`,
  '',
  '| Candidate | Training loss | Holdout loss | Training improvement | Eligible | Rejection reasons |',
  '| ---: | ---: | ---: | ---: | --- | --- |',
  ...s.candidates.map(row),
  '',
  'Independent candidate comparisons only. Read report.json for full measurements; no Sites adoption or development-loop claim.',
  ''
 ].join('\n');
}
module.exports={buildSummary,summaryText};
