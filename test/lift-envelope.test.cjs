const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/lift-envelope.cjs');
const fixture={n:74,dx:.39,dy:-.16,angle:-.80,bend:-.028,twist:-.08,lift:.068,heel:.11,toe:.16,side:1,radius:.11,gap:.002};
test('lift envelope has finite four-dimensional coefficients and no ground or ball penetration',()=>{
 const a=evaluate({amplitude:0,margin:.007,iterations:120},fixture);
 const p={amplitude:.0002,margin:.007,iterations:120},b=evaluate(p,fixture);
 assert.ok(a.ok&&b.ok&&Number.isFinite(b.loss)&&b.loss<a.loss&&b.move>0);
 assert.deepEqual(b,evaluate(p,fixture));
 assert.ok(b.metrics.every((r,i)=>r.every((d,j)=>d.every((x,k)=>x<=a.metrics[i][j][k]+1e-13))));
});
