'use strict';

const {curve} = require('./late-shoe-braking.cjs');
const norm = v => Math.hypot(...v);
const diff = (a,b) => a.map((value,i) => value-b[i]);
const dot = (a,b) => a.reduce((sum,value,i) => sum+value*b[i],0);
const point = (sample,r) => [
  sample.p[0]+r*Math.cos(sample.a), sample.p[1]+r*Math.sin(sample.a), sample.p[2]
];
const sumSquared = v => v.reduce((sum,row) => sum+dot(row,row),0);

function measure(path) {
  const velocity = path.slice(1).map((p,i) => diff(p,path[i]));
  const acceleration = velocity.slice(1).map((v,i) => diff(v,velocity[i]));
  const jerk = acceleration.slice(1).map((a,i) => diff(a,acceleration[i]));
  const magnitudes = acceleration.map(norm);
  const peak = Math.max(...magnitudes);
  const peakIndex = magnitudes.indexOf(peak);
  return {
    speed:Math.max(...velocity.map(norm)), peak,
    energy:sumSquared(acceleration), jerk:sumSquared(jerk),
    at:peakIndex+1, vector:acceleration[peakIndex]
  };
}

function inspect(f, path) {
  const geometry = path.map(sample => [point(sample,-f.heel),point(sample,f.toe)]);
  const metrics = {
    center:measure(path.map(sample => sample.p)),
    heel:measure(geometry.map(pair => pair[0])), toe:measure(geometry.map(pair => pair[1]))
  };
  let ground=Infinity, clearance=Infinity, rigidError=0;
  for(const [heel,toe] of geometry) {
    const span=diff(toe,heel);
    ground=Math.min(ground,heel[2],toe[2]);
    rigidError=Math.max(rigidError,Math.abs(norm(span)-f.heel-f.toe));
    for(const obstacle of f.obstacles) {
      const relative=diff(obstacle.slice(0,3),heel);
      const u=Math.max(0,Math.min(1,dot(span,relative)/dot(span,span)));
      clearance=Math.min(clearance,norm(diff(relative,span.map(x=>x*u)))-obstacle[3]);
    }
  }
  return {metrics,ground,clearance,rigidError};
}

function evaluate(profile, fixture) {
  const start=curve(fixture);
  const base=inspect(fixture,start);
  const peak=base.metrics.heel;
  let accepted=base, fixed=true, moved=0;
  const first=Math.max(2,peak.at-Math.round(fixture.n*profile.halfWidth));
  const last=Math.min(fixture.n-2,peak.at+Math.round(fixture.n*profile.halfWidth));
  if (profile.amplitude>0 && peak.at>first+2 && peak.at<last-2) {
    const v=profile.horizontal?[peak.vector[0],peak.vector[1],0]:peak.vector;
    const size=norm(v);
    if(size>0) {
      const trial=start.map((sample,i) => {
        if(i<=first||i>=last)return sample;
        const t=(i-first)/(last-first);
        const bump=profile.amplitude*64*t**3*(1-t)**3;
        return {p:sample.p.map((value,j)=>value+v[j]*bump/size),a:sample.a};
      });
      const observed=inspect(fixture,trial);
      fixed=trial.every((s,i)=>s.a===start[i].a&&(i>first&&i<last||s===start[i]));
      const stable=Object.keys(base.metrics).every(point =>
        ['speed','peak','energy','jerk'].every(key=>observed.metrics[point][key]<=base.metrics[point][key]+1e-13));
      if(fixed&&stable&&observed.ground>=-1e-10&&observed.clearance>=0&&observed.rigidError<1e-10) {
        accepted=observed;
        moved=Math.max(...trial.map((sample,i)=>norm(diff(sample.p,start[i].p))));
      }
    }
  }
  return {ok:fixed&&accepted.ground>=-1e-10&&accepted.clearance>=0&&accepted.rigidError<1e-10&&moved<=.006,
    loss:accepted.metrics.heel.peak*480**2,fixed,moved,...accepted};
}
module.exports={evaluate};
