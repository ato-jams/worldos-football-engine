'use strict';
// Manufactured planar rigid-shoe lift with a nearby ball. No real-player
// observations or Sites implementation. Distances m, time step 1/480 s.
const norm=Math.hypot, mag=v=>norm(...v),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,c)=>a.map(x=>x*c),sub=(a,b)=>add(a,mul(b,-1));
const st=[[-1,1],[1,-2,1],[-1,3,-3,1]];
const diff=(p,c)=>Array.from({length:p.length-c.length+1},(_,i)=>c.reduce((s,x,j)=>add(s,mul(p[i+j],x)),[0,0,0]));
const smooth=t=>t*t*t*(10+t*(-15+6*t)), bump=t=>64*t**3*(1-t)**3;
function evaluate(p,f){
 const n=f.n,ys=f.toe,rr=[-f.heel,0,f.toe],count=n+5;
 const retimed=f.phase==='release-retimed';
 const boundary=f.phase==='release-boundary';
 const coupled=f.phase==='launch-coupled'||retimed||boundary;
 const plateau=f.phase==='launch-plateau'||coupled;
 const released=f.phase==='release'||retimed,heelFocus=f.phase==='recovery'||released,targetPoint=heelFocus?0:2;
 const pose=j=>{
  const elapsed=(j-2)/n,t=Math.max(0,Math.min(1,elapsed)),s=smooth(t),b=bump(t);
  const center=heelFocus||plateau?f.turnCenter:.17,width=heelFocus||plateau?f.turnWidth:.12;
  const turn=b*Math.exp(-(((t-center)/width)**2));
  // A moving release boundary: nonzero pre/post velocity, with a smooth decay to zero at landing.
  const releaseShape=elapsed<0?elapsed:t*(1-t)**3*(1+3*t);
  const carry=released||plateau?f.carry*releaseShape:0;
  const yawCarry=coupled?f.yawCarry*releaseShape:0;
  return {x:[f.dx*s+carry,f.dy*s+f.bend*turn,f.lift*b],yaw:f.angle*s+f.twist*turn+yawCarry};
 };
 const raw=Array.from({length:count},(_,j)=>pose(j));
 const point=(r,i)=>i===3?[0,0,r.yaw*ys]:add(r.x,[rr[i]*Math.cos(r.yaw),rr[i]*Math.sin(r.yaw),0]);
 const ball=raw.map(r=>add(point(r,2),[-Math.sin(r.yaw)*f.side*(f.radius+f.gap),Math.cos(r.yaw)*f.side*(f.radius+f.gap),.01]));
 function gap(r,j){const x=point(r,0),v=sub(point(r,2),x),w=sub(ball[j],x),u=Math.max(0,Math.min(1,dot(w,v)/dot(v,v)));return mag(sub(w,mul(v,u)))-f.radius;}
 const stat=v=>[Math.max(...v.map(mag)),v.reduce((s,x)=>s+dot(x,x),0)];
 const data=r=>[0,1,2,3].map(i=>st.map(c=>diff(r.map(x=>point(x,i)),c)));
 const values=r=>data(r).map(o=>o.map(stat)),base=data(raw),metrics=values(raw);
 const validate=r=>({floor:Math.min(...r.map(x=>x.x[2])),gap:Math.min(...r.map(gap)),
  rigid:Math.max(...r.map(x=>Math.abs(mag(sub(point(x,2),point(x,0)))-f.heel-f.toe))),
  fixed:r.every((x,j)=>j>(plateau?5:released?4:3)&&j<count-3||x.yaw===raw[j].yaw&&mag(sub(x.x,raw[j].x))===0)});
 let chosen=raw,after=metrics,move=0;
 if(boundary&&(p.blend>0||p.turn>0)){
  const first=5,last=2+Math.round(n*p.span);
  const nodes=[first-2,first-1,first,last,last+1,last+2];
  const candidate=raw.map((r,j)=>{
   if(j<=first||j>=last)return r;
   const x=r.x.slice();
   for(let axis=0;axis<2;axis++){
    const target=nodes.reduce((sum,a)=>sum+raw[a].x[axis]*nodes.reduce((w,b)=>a===b?w:w*(j-b)/(a-b),1),0);
    x[axis]+=p.blend*(target-x[axis]);
   }
   const angle=nodes.reduce((sum,a)=>sum+raw[a].yaw*nodes.reduce((w,b)=>a===b?w:w*(j-b)/(a-b),1),0);
   const yaw=r.yaw+(p.turn??0)*(angle-r.yaw);
   const heelShift=sub(point({...r,yaw},0),point(r,0));
   return {...r,x:add(x,mul(heelShift,-(p.shoeCoupling??0))),yaw};
  });
  const v=validate(candidate),m=values(candidate);
  const displacement=Math.max(...candidate.map((x,j)=>mag(sub(x.x,raw[j].x))));
  const energy=(series,order)=>series.slice(order===1?5:4,n-order+2).reduce((sum,v)=>sum+dot(v,v),0);
  const guard=data(candidate).every((series,i)=>[1,2].every(o=>energy(series[o],o)<=energy(base[i][o],o)+1e-13));
  if(guard&&v.fixed&&v.floor>=-1e-10&&v.gap>=0&&v.rigid<1e-10&&displacement<=.004&&
   m[targetPoint][1][0]<metrics[targetPoint][1][0]&&m.every((a,i)=>a.every((b,o)=>b.every((x,k)=>x<=metrics[i][o][k]+1e-13)))){
   chosen=candidate;after=m;move=displacement;
  }
 }else if(retimed&&p.clockShift!==0){
  const last=Math.min(n-2,Math.round(n*p.clockWindow));
  const shift=j=>j<=5||j>=last?0:p.clockShift*bump((j-5)/(last-5));
  const times=raw.map((_,j)=>j+shift(j));
  if(times.every((t,j)=>!j||t>times[j-1])){
   const candidate=times.map(pose),v=validate(candidate),m=values(candidate);
   const energy=(series,order)=>series.slice(order===1?4:3,-2).reduce((sum,v)=>sum+dot(v,v),0);
   const guard=data(candidate).every((series,i)=>[1,2].every(o=>energy(series[o],o)<=energy(base[i][o],o)+1e-13));
   if(guard&&v.fixed&&v.floor>=-1e-10&&v.gap>=0&&v.rigid<1e-10&&m[targetPoint][1][0]<metrics[targetPoint][1][0]&&m.every((a,i)=>a.every((b,o)=>b.every((x,k)=>x<=metrics[i][o][k]+1e-13)))){
    chosen=candidate;after=m;move=Math.max(...candidate.map((x,j)=>mag(sub(x.x,raw[j].x))));
   }
  }
 }else if(p.amplitude>0){
  const windows=plateau ?
   [[5,.22],[5,.32],[5,.48],[5,.64],[7,.79],[11,.94],[Math.round(n*.22),.96]] :
   released ? [[4,.20],[4,.30],[4,.43],[4,.70],[8,.58],[12,.93],[Math.round(n*.22),.96]] : heelFocus
   ? [[5,.97],[Math.round(n*.18),.92],[Math.round(n*.24),.87],[Math.round(n*.34),.98],[Math.round(n*.42),.95]]
   : [[3,.30],[3,.46],[3,.63],[4,.80],[6,.40],[6,.60],[9,.74]];
  const modes=windows.flatMap(([start,end])=>{
   const last=Math.min(n-1,Math.floor(n*end));if(last-start<((released||plateau)?8:12))return [];
   return [raw.map((_,j)=>j>start&&j<last?bump((j-start)/(last-start)):0)];
  });
  const derivatives=(r,i,axis)=>i===3?[0,0,axis===3?1:0]:axis===3?[-rr[i]*Math.sin(r.yaw)/ys,rr[i]*Math.cos(r.yaw)/ys,0]:[axis===0?1:0,axis===1?1:0,axis===2?1:0];
  const basis=base.map((o,i)=>st.map(c=>modes.flatMap(m=>[0,1,2,3].map(axis=>diff(raw.map((r,j)=>mul(derivatives(r,i,axis),m[j])),c)))));
  const grad=(i,o,start,end)=>basis[i][o].map(v=>v.slice(start,end).reduce((s,x,j)=>s+dot(x,base[i][o][start+j]),0));
  // Freeze yaw in the launch-plateau trials so translational shaping
  // cannot manufacture lower toe acceleration by rotating the contact geometry.
  const subspace=g=>plateau&&(!coupled||!p.allowYaw)?g.map((x,j)=>j%4===3?0:x):g;
  const unit=g=>{const v=subspace(g),length=mag(v);return length>1e-20?mul(v,1/length):null;};
  const constraints=[];
  const push=g=>{const a=unit(g);if(a)constraints.push(a);};
  const a=base[targetPoint][1].map(mag),peak=Math.max(...a),idx=a.indexOf(peak),goal=unit(grad(targetPoint,1,
   Math.max(0,idx-(plateau?p.peakRadius:0)),Math.min(a.length,idx+1+(plateau?p.peakRadius:0))));
  base.forEach((point,i)=>point.forEach((v,o)=>{
   push(grad(i,o,0,v.length));const m=Math.max(...v.map(mag));
   for(let j=0;j<v.length;j++)if(mag(v[j])>=m*.997)push(grad(i,o,j,j+1));
  }));
  const approach=a=>Math.max(...a.slice(-14).map(mag));
  if(plateau){
   const a=base[1][1],limit=approach(a);
   for(let j=a.length-14;j<a.length;j++)if(mag(a[j])>=limit*.997)push(grad(1,1,j,j+1));
  }
  if(released){
   // Release fixes the first two post-event poses; protect the interior
   // acceleration and jerk energies independently of the contact join.
   base.forEach((o,i)=>{push(grad(i,1,4,o[1].length-2));push(grad(i,2,3,o[2].length-2));});
  }
  raw.forEach((r,j)=>{
   if(r.x[2]<.002)push(modes.flatMap(m=>[0,0,-m[j],0]));
   if(gap(r,j)>.006)return;
   const h=.00001,axis=[0,1,2,3].map(i=>{
    const changed=sgn=>({...r,x:r.x.map((x,k)=>x+(k===i?sgn*h:0)),yaw:r.yaw+(i===3?sgn*h/ys:0)});
    return -(gap(changed(1),j)-gap(changed(-1),j))/(2*h);
   });push(modes.flatMap(m=>mul(axis,m[j])));
  });
  if(goal){
   let dir=mul(goal,-1);
   for(let pass=0;pass<p.iterations;pass++)for(const g of constraints){const excess=dot(dir,g)+p.margin;if(excess>0)dir=sub(dir,mul(g,excess));}
   const delta=raw.map((_,j)=>[0,1,2,3].map(axis=>modes.reduce((s,m,i)=>s+m[j]*dir[4*i+axis],0))),size=Math.max(...delta.map(mag));
   if(size>1e-10&&dot(goal,dir)<-1e-4){
    const change=delta.map(v=>mul(v,p.amplitude/size));
    const candidate=raw.map((r,j)=>({x:add(r.x,change[j].slice(0,3)),yaw:r.yaw+change[j][3]/ys}));
    const v=validate(candidate),m=values(candidate);
    const releaseGuard=!released||[1,2].every(o=>data(candidate).every((a,i)=>{
     const energy=x=>x.slice(o===1?4:3,-2).reduce((s,v)=>s+dot(v,v),0);
     return energy(a[o])<=energy(base[i][o])+1e-13;
    }));
    const approachGuard=!plateau||approach(data(candidate)[1][1])<=approach(base[1][1])+1e-13;
    if(approachGuard&&releaseGuard&&v.fixed&&v.floor>=-1e-10&&v.gap>=0&&v.rigid<1e-10&&m[targetPoint][1][0]<metrics[targetPoint][1][0]&&m.every((a,i)=>a.every((b,o)=>b.every((x,k)=>x<=metrics[i][o][k]+1e-13)))){
     chosen=candidate;after=m;move=p.amplitude;
    }
   }
  }
 }
 const v=validate(chosen);
 return {ok:Number.isFinite(after[targetPoint][1][0])&&v.fixed&&v.floor>=-1e-10&&v.gap>=0&&v.rigid<1e-10&&move<=.004,loss:after[targetPoint][1][0]*480**2,metrics:after,move,...v};
}
module.exports={evaluate};
