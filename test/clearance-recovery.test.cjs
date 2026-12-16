const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/clearance-recovery.cjs');
const fixture={n:80,dx:.37,dy:.15,angle:.85,bend:.035,twist:-.07,lift:.06,heel:.11,toe:.16,side:1,radius:.11,gap:.002};
test('constrained synthetic recovery is deterministic, with fixed endpoints and rigid shape',()=>{
 const baseline={amplitude:0,margin:.02,iterations:80},a=evaluate(baseline,fixture);
 assert.ok(a.ok&&a.loss>0);
 const p={...baseline,amplitude:.0015},b=evaluate(p,fixture);
 assert.deepEqual(b,evaluate(p,fixture));assert.ok(b.ok&&b.loss<=a.loss);
 assert.ok(b.metrics.every((r,i)=>r.every((d,j)=>d.every((x,k)=>x<=a.metrics[i][j][k]+1e-13))));
});

test('short recovery fixes the last two free samples as well as endpoints',()=>{
 const q={...fixture,n:65,dx:.26,dy:.14,angle:.60,heel:.095,toe:.155,gap:.0015};
 const baseline={amplitude:0,margin:.01,iterations:50};
 const a=evaluate(baseline,q),b=evaluate({...baseline,amplitude:.0015},q);
 assert.ok(b.ok&&b.fixed&&b.loss<a.loss&&b.move>0);
});
