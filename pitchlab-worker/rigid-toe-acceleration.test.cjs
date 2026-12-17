'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate,exact,estimate}=require('./adapters/rigid-toe-acceleration.cjs');
const f={translation:[[0,1,3,7],[.2,3,-2,-8]],angle:[-.4,7,-18,30],radius:.14,hz:480,times:[0,.03,.08,.13]};
test('constant angular velocity gives centripetal acceleration and no tangential acceleration',()=>{
 const a=exact({...f,translation:[[0,0,0,0],[0,0,0,0]],angle:[0,10,0,0],radius:.2},0);
 assert.deepEqual(a.point,[-20,0]);
});
test('higher order differences reduce error versus analytic decomposition without changing rigidity',()=>{
 const a=evaluate({stencil:3},f),b=evaluate({stencil:5},f),c=evaluate({stencil:7},f);
 assert(a.ok&&b.ok&&c.ok&&c.loss<b.loss&&b.loss<a.loss);
});
test('turns spanning angle wrap use rigid coordinates, not angle subtraction',()=>{
 const a=estimate({...f,angle:[Math.PI,7,-18,30]},0,1/480,5);
 assert(a.closure<1e-7&&a.rigidity<1e-12);
});
test('mirror conserves scalar error and reverses lateral signed acceleration',()=>{
 const a=exact(f,.08),b=exact({...f,translation:[f.translation[0],f.translation[1].map(x=>-x)],angle:f.angle.map(x=>-x)},.08);
 assert(Math.abs(a.point[0]-b.point[0])<1e-12);
 assert(Math.abs(a.point[1]+b.point[1])<1e-12);
});
