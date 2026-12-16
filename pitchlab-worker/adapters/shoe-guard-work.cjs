'use strict';

const stencils=[[-1,1],[1,-2,1],[-1,3,-3,1]];
const radius=[0,-.09,.15,.026,-.025];
const norm=([x,y,z])=>Math.hypot(x,y,z);
const square=([x,y,z])=>x*x+y*y+z*z;
const smooth=t=>t*t*t*(10+t*(-15+t*6));

function compare(mode,{n,length,turn,shift,lift,center},collect){
 const bounds=(order,m)=>order===1?[[0,m],[5,n+1],[0,4],[n-11,n+1]]:order===2?[[0,m],[4,n]]:[[0,m]];
 const base=radius.map(offset=>Array.from({length:n+5},(_,i)=>{
  const t=Math.max(0,Math.min(1,(i-2)/n)),a=turn*smooth(t);
  const bump=i>=6&&i<=n-2?Math.max(0,1-((t-center)/.20)**2)**3:0;
  return [length*smooth(t)+offset*Math.cos(a)+.012*shift*bump,
   .2*smooth(t)+offset*Math.sin(a)+.012*bump,lift*64*t**3*(1-t)**3];
 }));
 const differences=(rows,c)=>{
  const count=rows.length-c.length+1;
  if(collect)collect(count);
  return Array.from({length:count},(_,i)=>{
   const v=[0,0,0];
   for(let j=0;j<c.length;j++)for(let k=0;k<3;k++)v[k]+=c[j]*rows[i+j][k];
   return v;
  });
 };
 const measure=(rows,order)=>bounds(order,rows.length).map(([start,end])=>{
  let peak=0,energy=0;
  for(let i=start;i<end;i++){
   const q=square(rows[i]);
   peak=Math.max(peak,q);
   energy+=q;
  }
  return [peak,energy];
 });
 const measures=base.map(rows=>stencils.map((c,r)=>measure(differences(rows,c),r)));
 const focus=2;
 let best=Math.max(...differences(base[focus],stencils[1]).map(norm));
 let selected=null;
 const decisions=[];
 for(const amp of [.001,-.001,.004,-.004,.012,-.012,.03,-.03]){
  const rows=base.map(pointPath=>pointPath.map((v,i)=>{
   if(i<6||i>n-2)return v;
   const t=(i-2)/n,bump=Math.max(0,1-((t-center)/.20)**2)**3;
   return [v[0]+amp*shift*bump,v[1]+amp*bump,v[2]];
  }));
  const accel=differences(rows[focus],stencils[1]),peak=Math.max(...accel.map(norm));
  const axes=rows.keys(),targets=mode===2?[0,1,2,3,4]:[2,0,1,3,4];
  let valid=peak<best;
  if(mode===0||valid)for(const k of mode===0?axes:targets){
   for(const [r,c] of stencils.entries()){
    const m=measure(k===focus&&r===1?accel:differences(rows[k],c),r);
    if(m.some((p,i)=>p.some((x,j)=>x>measures[k][r][i][j]+1e-19)))valid=false;
    if(mode===2&&!valid)break;
   }
   if(mode===2&&!valid)break;
  }
  if(valid){best=peak;selected=amp;}
  decisions.push(valid);
 }
 return {best,selected,decisions};
}

function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isInteger(fixture.n)||fixture.n<32||fixture.n>150
  ||!['length','turn','shift','lift','center'].every(key=>Number.isFinite(fixture[key])))return {ok:false,loss:1e9};
 let vectors=0;
 const result=compare(mode,fixture,n=>vectors+=n);
 const expected=compare(0,fixture);
 return {ok:JSON.stringify(result)===JSON.stringify(expected),loss:vectors,...result};
}

module.exports={evaluate};
