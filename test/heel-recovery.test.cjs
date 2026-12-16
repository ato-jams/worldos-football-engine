const test=require('node:test');
const assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/heel-recovery.cjs');
const fixture={n:79,dx:.36,dy:-.21,angle:.72,bend:-.06,twist:.03,lift:.06,heel:.09,toe:.17,obstacles:[[0,.6,.06,.1]]};
const baseline={halfWidth:.32, amplitude:0, horizontal:1};

test('heel redistribution preserves yaw, endpoint states, rigid length and each motion guard',()=>{
  const a=evaluate(baseline,fixture);
  assert.ok(a.ok&&a.loss>0);
  for(const horizontal of [0,1]) {
    const profile={...baseline,horizontal,amplitude:.002};
    const b=evaluate(profile,fixture);
    assert.deepEqual(b,evaluate(profile,fixture));
    assert.ok(b.ok&&b.fixed&&b.loss<=a.loss);
    for(const point of Object.keys(a.metrics))
      for(const key of ['speed','peak','energy','jerk'])
        assert.ok(b.metrics[point][key]<=a.metrics[point][key]+1e-13);
  }
});
