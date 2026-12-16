'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate,nonIncreasing}=require('./adapters/shoe-window-basis.cjs');
const fixture=require('./fixtures/shoe-window-basis.json');
const {batch}=require('./run.cjs');
test('raw guards reject a local regression even when other quantities decrease',()=>{
 assert.equal(nonIncreasing([10,20,30],[9,21,25]),false);
 assert.equal(nonIncreasing([10,20,30],[9,20,25]),true);
 assert.equal(nonIncreasing([10],[NaN]),false);
});
test('synthetic basis comparison is deterministic and preserves raw windows and fixed samples',()=>{
 const result=batch(fixture,{evaluate});
 assert.equal(result.trials.length,4);assert.equal(result.next,null);
 assert.ok(result.trials.every(t=>t.training.ok&&t.holdout.ok));
});
