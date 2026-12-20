'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),joint=require('./adapters/variable-cop-com-friction.cjs');
// Exact rational values of binary64 input scalars. Integer oracle, not
// another floating point implementation of the converted halfplane code.
const gcd=(a,b)=>{a=a<0n?-a:a;b=b<0n?-b:b;while(b){[a,b]=[b,a%b];}return a||1n;};
function Q(n,d=1n){if(!d)throw Error('zero denominator');if(d<0n){n=-n;d=-d;}const g=gcd(n,d);return [n/g,d/g];}
const bits=new DataView(new ArrayBuffer(8));
function q(x){if(!Number.isFinite(x))throw Error('nonfinite');bits.setFloat64(0,x);const u=bits.getBigUint64(0),e=Number(u>>52n&2047n),m=(u&((1n<<52n)-1n))+(e?1n<<52n:0n),s=u>>63n?-1n:1n,k=(e||1)-1023-52;return k>=0?Q(s*m<<BigInt(k)):Q(s*m,1n<<BigInt(-k));}
const add=(a,b)=>Q(a[0]*b[1]+b[0]*a[1],a[1]*b[1]),neg=a=>Q(-a[0],a[1]),sub=(a,b)=>add(a,neg(b)),mul=(a,b)=>Q(a[0]*b[0],a[1]*b[1]),div=(a,b)=>Q(a[0]*b[1],a[1]*b[0]),cmp=(a,b)=>a[0]*b[1]<b[0]*a[1]?-1:a[0]*b[1]>b[0]*a[1]?1:0,min=(...a)=>a.reduce((x,y)=>cmp(x,y)<=0?x:y),max=(...a)=>a.reduce((x,y)=>cmp(x,y)>=0?x:y),num=a=>Number(a[0])/Number(a[1]);
const zero=Q(0n),one=Q(1n),half=Q(1n,2n),dt=Q(1n,480n);
function exactSlice(f){
 const p=q(f.p[0]),v=q(f.v[0]),d=q(f.drag[0]),N=q(f.load.total),h=q(f.h),m=q(f.mass),om=q(f.omega),prev=q(f.load.previous),delta=mul(q(f.load.slew),dt),
 a0=max(zero,q(f.load.lower),sub(prev,delta),sub(one,div(q(f.load.cap[1]),N))),a1=min(one,q(f.load.upper),add(prev,delta),div(q(f.load.cap[0]),N));
 if(cmp(a0,a1)>0)return {kind:'empty',reason:'normal'};
 const w=(i,b)=>sub(q(b?Math.max(...f.patches[i].map(x=>x[0])):Math.min(...f.patches[i].map(x=>x[0]))),p),mix=(a,x,y)=>add(mul(a,x),mul(sub(one,a),y)),
 minPressure=min(...[a0,a1].map(a=>mix(a,w(0,false),w(1,false)))),maxPressure=max(...[a0,a1].map(a=>mix(a,w(0,true),w(1,true)))),R=mul(h,q(f.mu));
 let lo=max(minPressure,neg(R)),hi=min(maxPressure,R);
 const k=div(N,mul(m,h)),pc=mul(half,mul(k,mul(dt,dt))),cc=add(pc,div(mul(k,dt),om)),baseP=add(add(p,mul(v,dt)),mul(half,mul(d,mul(dt,dt)))),baseV=add(v,mul(d,dt)),baseC=add(baseP,div(baseV,om));
 for(const z of f.regions){
  const b=div(sub(z.kind==='position'?baseP:baseC,q(z.anchor[0])),z.kind==='position'?pc:cc);
  if(z.normal[0]>0)lo=max(lo,b);else hi=min(hi,b);
 }
 const c=cmp(lo,hi),target=sub(q(f.target[0]),p);
 return {kind:c>0?'empty':c===0?'boundary':'nonempty',width:num(sub(hi,lo)),point:c>0?null:num(min(hi,max(lo,target)))};
}
// Conservative precision contract for this bounded horizontal axis
// fixture. World anchors and current state are binary64; subtraction
// and conversion by O(dt^2) can magnify absolute rounding. Error band
// deliberately overestimates basic-op rounding, under stated bounded
// inputs. It is NOT a generic certified floating-point error theorem.
function conditioned(f){
 const c=joint.prepare(f);if(c.kind!=='ok')return {kind:'unknown'};
 const u=supportRange(c.sh),R=c.R;let lo=Math.max(u[0],-R),hi=Math.min(u[1],R),band=8e-8;
 for(let i=0;i<f.regions.length;i++){
  const z=f.regions[i],r=c.planes[i],coeff=z.kind==='position'?c.pc:c.cc,scale=Math.max(1,Math.abs(f.p[0]),Math.abs(z.anchor[0]),Math.abs(f.v[0]),Math.abs(f.drag[0]));
  band=Math.max(band,128*Number.EPSILON*scale/coeff+8e-8);
  if(r.n[0]>0)hi=Math.min(hi,r.b/r.n[0]);else lo=Math.max(lo,r.b/r.n[0]);
 }
 if(hi-lo < -band)return {kind:'empty',band};
 if(hi-lo <= band)return {kind:'unknown',band};
 // A late witness failure/unavailable sample is unknown rather than a
 // successful projected geometry or a claim of physical impossibility.
 const r=joint.pipeline(f,3);
 if(f.lateWitness!=='verified'||r.kind!=='nonempty'||!r.point||!joint.verify(c,r.point,r.selected,r.witness).ok)return {kind:'unknown',band};
 return {kind:'nonempty',band,point:r.point[0]};
}
function supportRange(sh){
 const lo=sh.p.map(x=>Math.min(...x.map(v=>v[0]))),hi=sh.p.map(x=>Math.max(...x.map(v=>v[0]))),mix=(a,v)=>a*v[0]+(1-a)*v[1];
 return [Math.min(mix(sh.lo,lo),mix(sh.hi,lo)),Math.max(mix(sh.lo,hi),mix(sh.hi,hi))];
}
function make(i,shift,kind,delta,lateWitness='verified'){
 const recipe={seed:119321+i*2713,index:i},f=joint.makeFixture(recipe,0);
 const h=.61+.015*(i%13),mass=55+i%21,N=440+7*(i%41),mu=.07+.01*(i%9),v=.2+.013*i,d=-.2+.01*(i%17),omega=3.1+.03*(i%11),p=shift+.125,R=h*mu,k=N/(h*mass),T=1/480,pc=.5*k*T*T,cc=pc+k*T/omega,bp=p+v*T+.5*d*T*T,bc=bp+(v+d*T)/omega,coeff=kind==='position'?pc:cc,base=kind==='position'?bp:bc;
 const box=(x0,x1)=>[[p+x0,-.15],[p+x1,-.15],[p+x1,.15],[p+x0,.15]];
 return {...f,p:[p,0],v:[v,0],drag:[d,0],moment:[0,0],target:[p+R*1.7,0],patches:[box(-.19,-.015),box(.015,.21)],h,mass,dt:T,omega,mu,load:{...f.load,total:N,previous:.5,slew:40,dt:T,cap:[N,N],target:.51},regions:[{kind,normal:[1,0],anchor:[base-coeff*(R+delta),0]}],lateWitness};
}
test('480 Hz exact binary-rational slice: world subtraction, normal interval, friction and next COM/capture',()=>{
 const tally={cases:0,baseMismatch:0,baseUnknown:0,extraUnknown:0,conditionedFalse:0,conditionedUnknown:0,clearPass:0,clearReject:0,maxError:0};
 for(let i=0;i<12;i++)for(const shift of [0,10,1000,8000])for(const kind of ['position','capture'])for(const delta of [-.03,-1e-4,-2e-7,-2e-9,0,2e-9,2e-7,1e-4,.03]){
  const f=make(i,shift,kind,delta),ref=exactSlice(f),naive=joint.pipeline(f,3),safe=conditioned(f);tally.cases++;
  if(naive.kind==='nonempty'&&ref.kind!=='nonempty'||naive.kind==='empty'&&ref.kind==='nonempty')tally.baseMismatch++;
  if(naive.kind==='unknown')tally.baseUnknown++;if(safe.kind==='unknown'&&naive.kind!=='unknown')tally.extraUnknown++;
  if(safe.kind==='nonempty'&&ref.kind!=='nonempty'||safe.kind==='empty'&&ref.kind==='nonempty')tally.conditionedFalse++;
  if(safe.kind==='unknown')tally.conditionedUnknown++;
  if(safe.kind==='nonempty'){tally.clearPass++;tally.maxError=Math.max(tally.maxError,Math.abs(safe.point-ref.point));assert.ok(Math.abs(safe.point-ref.point)<=safe.band);}
  if(safe.kind==='empty')tally.clearReject++;
 }
 assert.equal(tally.baseMismatch,0);assert.equal(tally.conditionedFalse,0);assert.ok(tally.clearPass>0&&tally.clearReject>0&&tally.conditionedUnknown>0);
 // Report rather than conceal any baseline discrepancy in this new
 // 480Hz domain; this PR is a validation-only test, no engine adoption.
 console.log('MICROSTEP_CONDITIONING '+JSON.stringify(tally));
});
test('480 Hz positive geometry alone cannot certify late unavailable/missed physical witness',()=>{
 let verified=0;for(let i=0;i<12;i++)for(const kind of ['position','capture']){
  const f=make(i,0,kind,-.03),ref=exactSlice(f),r=conditioned(f);
  if(ref.kind==='nonempty'&&r.kind==='nonempty'){verified++;for(const status of ['late-failed','unobserved'])assert.equal(conditioned({...f,lateWitness:status}).kind,'unknown');}
 }
 assert.equal(verified,24);
});

test('480 Hz constrained normal share and unequal caps remain checked with friction/region intersection',()=>{
 let cases=0;
 for(let i=0;i<12;i++)for(const shift of [0,1000])for(const kind of ['position','capture']){
  const f=make(i,shift,kind,-.03),N=f.load.total;
  f.load.previous=.44+.01*(i%7);f.load.slew=2+3*(i%8);f.load.cap=[N*(.49+.005*(i%5)),N*(.54+.008*(i%7))];
  const ref=exactSlice(f),safe=conditioned(f);
  if(safe.kind==='nonempty'){assert.equal(ref.kind,'nonempty');assert.ok(Math.abs(safe.point-ref.point)<=safe.band);}
  if(safe.kind==='empty')assert.equal(ref.kind,'empty');
  cases++;
 }
 assert.equal(cases,48);
});
