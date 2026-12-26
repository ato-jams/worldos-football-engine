/* PitchLab controller duel: deliberately reduced planar player/boot proxies.
 * Ball uses the existing authoritative BallPhysics. No possession teleport,
 * predefined moves, imposed winners or actor-order advantage. All distances SI. */
(function(root){
'use strict';
const B=root.BallPhysics, H=1/240, DEC=12, X=6,Y=4,GOAL=1.55, R=.30, SHOE=.105, REACH=.79, EFF=2.8, LIMIT=240*18;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s),dot=(a,b)=>a.reduce((r,x,i)=>r+x*b[i],0),len=a=>Math.hypot(...a),clamp=(x,l,h)=>Math.min(h,Math.max(l,x)),unit=a=>len(a)>1e-10?mul(a,1/len(a)):a.map(()=>0),cap=(a,m)=>len(a)>m?mul(unit(a),m):a.slice(),mix=(a,b,t)=>add(a,mul(sub(b,a),t)),v2=a=>a.slice(0,2),v3=a=>[...a,0],wrap=a=>Math.atan2(Math.sin(a),Math.cos(a)),angle=a=>Math.atan2(a[1],a[0]),rotate=(a,t)=>[a[0]*Math.cos(t)-a[1]*Math.sin(t),a[0]*Math.sin(t)+a[1]*Math.cos(t)];
const profiles=Object.freeze({balanced:{pace:4.4,acc:6.6,mass:75,label:'バランス'},fast:{pace:5.25,acc:7.8,mass:72,label:'スピード'},technical:{pace:4.5,acc:7.1,mass:68,label:'テクニック'},defensive:{pace:4.2,acc:6.7,mass:82,label:'守備'}});
function random(seed){let s=seed>>>0;return()=>{s=(Math.imul(s,1664525)+1013904223)>>>0;return s/4294967296}}
function initial(seed){const r=random(seed),positions=[[-2.25-r()*.6,(r()-.5)*1.8],[2.25+r()*.6,(r()-.5)*1.8]];
 const first=seed%2,goal=first?-1:1,at=positions[first];
 return {positions,ball:[at[0]+goal*.57,at[1]+(r()-.5)*.14,.11],velocity:[0,0,0]};}
// Match situations: alternate comparable finishing opportunities, in addition
// to midfield contests. These are legal dead-ball initial states only.
function roundSetup(seed,round){
 if(round!==1&&round!==3)return null;
 const rand=random(seed),side=(rand()-.5)*.65,sign=rand()<.5?-1:1;
 const q={positions:[[3.15,side],[3.9,side+sign*(1.45+rand()*.3)]],ball:[3.72,side,.11],velocity:[0,0,0]};
 if(round===3){q.positions=q.positions.reverse().map(p=>[-p[0],-p[1]]);q.ball=[-q.ball[0],-q.ball[1],q.ball[2]];}
 return q;
}
function create({seed=4,types=['balanced','balanced'],setup=null,reverse=false}={}){
 if(!Number.isInteger(seed)||seed<0||seed>4294967295||types.length!==2||types.some(x=>!profiles[x]))throw Error('初期条件');
 const q=setup??initial(seed),bc=B.config({dt:H});
 if(q.positions?.length!==2||q.positions.some(p=>p.length!==2||!p.every(Number.isFinite)||Math.abs(p[0])>X-R||Math.abs(p[1])>Y-R)||len(sub(...q.positions))<2*R||q.ball?.length!==3||!q.ball.every(Number.isFinite)||Math.abs(q.ball[0])>=X||Math.abs(q.ball[1])>=Y||q.ball[2]<bc.r)throw Error('初期配置');
 const bv=q.velocity??[0,0,0];if(bv.length!==3||!bv.every(Number.isFinite)||len(bv)>15)throw Error('球速度');
 const players=q.positions.map((p,i)=>{const aim=unit(sub(v2(q.ball),p)),offset=mul(aim,.20);return {id:i,goal:i===0?1:-1,type:types[i],profile:profiles[types[i]],p:p.slice(),v:[0,0],heading:angle(aim),offset,relV:[0,0],foot:add(p,offset),phase:'ready',recover:0,command:null,lastTouch:-1e9,touches:0}});
 return {seed,types:types.slice(),reverse,bc,players,ball:B.state(q.ball,bv),tick:0,outcome:'running',lastTouch:null,events:[],contactCount:[0,0],bodyContacts:0,simultaneous:0,peakPenetration:0,maxMomentumError:0,minSep:Infinity,trace:[],decisions:0};
}
function observe(m){return {tick:m.tick,ball:{p:m.ball.p.slice(),v:m.ball.v.slice()},players:m.players.map(a=>({p:a.p.slice(),v:a.v.slice(),heading:a.heading,goal:a.goal,lastTouch:a.lastTouch,profile:a.profile,intent:a.intent??null}))}}
function targetStick(p,t,pace){const d=sub(t,p);return cap(mul(d,2.5/pace),1)}
// Tactical controller. Possession is an observation, never a physical lock.
// A probe stores only the observed opponent position; its exit is re-evaluated
// using actual reaction, clear space, and ball availability.
function cpu(obs,i){
 const a=obs.players[i],o=obs.players[1-i],b=v2(obs.ball.p),bv=v2(obs.ball.v),
 g=unit(sub([a.goal*(X+.6),0],b)),side=[-g[1],g[0]],gap=len(sub(b,a.p)),ogap=len(sub(b,o.p)),
 dist=len(sub(a.p,o.p)),speed=len(bv),opp=sub(o.p,b),ahead=dot(opp,g),goalDist=len(sub([a.goal*X,0],b));
 const selfControl=gap<1.00&&speed<3.2&&(gap+.14<ogap||a.lastTouch>o.lastTouch&&gap<ogap+.36);
 const oppControl=ogap<1.05&&speed<3.2&&(ogap+.14<gap||o.lastTouch>a.lastTouch&&ogap<gap+.36);
 const pred=add(o.p,mul(o.v,.22)),clampPos=p=>[clamp(p[0],-X+R,X-R),clamp(p[1],-Y+R,Y-R)];
 const lane=(h,L=2.1)=>{const r=sub(pred,b),d=dot(r,h);return d<0?2:len(sub(r,mul(h,clamp(d,0,L))))};
 const edgeCost=h=>{
  const look=add(b,mul(h,1.25)),t=(a.goal*X-b[0])/(h[0]||1e-9),endY=b[1]+h[1]*t;
  const legal=t>=0&&t<1.25&&Math.abs(endY)<GOAL-.18;
  return Math.max(0,Math.abs(look[1])-(Y-.55))*4+(legal?0:Math.max(0,Math.abs(look[0])-(X-.36))*3);
 };
 function choose(angles){let result=g,best=-1e9;for(const d of angles){let h=rotate(g,d),score=dot(h,g)*1.25+Math.min(1.8,lane(h))*1.6-edgeCost(h);if(score>best){best=score;result=h}}return result}
 let aim=g,face=g,target,kind,touch=0,intent=null,move;
 let future=clampPos(add(b,mul(bv,clamp(gap/(a.profile.pace+1),.06,.30))));
 let shot=g,shotClear=-1;
 for(const y of [0,-1.10,1.10,-.58,.58]){
  const h=unit(sub([a.goal*(X+.22),y],b)),clear=lane(h,goalDist);
  if(clear>shotClear){shot=h;shotClear=clear;}
 }
 const shooting=selfControl&&goalDist<4.25&&shotClear>.68;
 if(selfControl){
  const old=a.intent,blocked=ahead>-.12&&ahead<3.25&&lane(g)<1.02,close=dist<1.18&&ahead>-.22&&lane(g)<.80;
  if(shooting){aim=shot;touch=.98;kind='シュート';}
  else if(close&&!(old?.phase==='burst'&&(obs.tick-old.tick)*H<.55&&lane(old.dir)>.68)){
   const away=unit(sub(b,o.p)),h=choose([-1.35,-.98,-.60,.60,.98,1.35,2.15,-2.15]);
   aim=unit(add(mul(away,.60),mul(h,.85)));if(edgeCost(aim)>1.0)aim=choose([-2.1,-1.57,-1.0,0,1.0,1.57,2.1]);touch=.16;kind='キープ・ブロック';face=g;
   intent={phase:'protect'};
  }else if(old?.phase==='probe'&&blocked){
   const sign=old.sign,reaction=dot(sub(o.p,old.opponent),old.side)*sign,age=(obs.tick-old.tick)*H;
   // If the defender shifts into the invitation, attack the other gap.
   const alternative=rotate(g,-sign*.80),shown=rotate(g,sign*.82);
   if((reaction>.22||dot(o.v,old.side)*sign>.60)&&lane(alternative)>.60){
    aim=alternative;touch=.48;kind='逆を突く';intent={phase:'burst',dir:aim,tick:obs.tick};
   }else if(age>.75||edgeCost(shown)>1.1||lane(shown)>1.10&&age>.32){
    aim=choose([-.92,-.58,0,.58,.92]);touch=.42;kind='空いた進路へ';intent={phase:'burst',dir:aim,tick:obs.tick};
   }else{aim=shown;face=shown;touch=.14;kind='フェイント・誘い';intent=old;}
  }else if(old?.phase==='burst'&&(obs.tick-old.tick)*H<.55&&lane(old.dir)>.54&&edgeCost(old.dir)<1.0){
   aim=unit(add(mul(old.dir,.65),mul(g,.35)));touch=.45;kind='突破';intent=old;
  }else if(blocked&&dist<3.6){
   const l=rotate(g,.82),r=rotate(g,-.82),sign=(lane(l)-edgeCost(l)>=lane(r)-edgeCost(r))?1:-1;
   aim=rotate(g,sign*.82);face=aim;touch=.14;kind='フェイント・誘い';
   intent={phase:'probe',tick:obs.tick,sign,side:side.slice(),opponent:o.p.slice()};
  }else{
   aim=choose([-.62,-.30,0,.30,.62]);touch=dist<1.55&&!blocked?.48:.35;kind=dist<1.55&&!blocked?'突破':'前進・キープ';intent={phase:'carry'};
   if(blocked){aim=choose([-.95,-.60,.60,.95]);touch=.19;kind='間合い調整';}
  }
  // Approach the ball at the intended contact side, with velocity feedback.
  const wish=mul(aim,touch*5.0),delta=sub(wish,bv),n=len(delta)>.16?unit(delta):aim;
  const stance=sub(add(b,mul(bv,.08)),mul(n,.47));
  target=clampPos(stance);
  const drive=add(mul(bv,.78),mul(sub(target,a.p),3.4));
  const pace=kind==='シュート'?a.profile.pace:kind==='突破'||kind==='逆を突く'||kind==='空いた進路へ'?3.1:1.75;
  move=mul(cap(drive,pace),1/a.profile.pace);
  if(kind!=='フェイント・誘い'&&kind!=='キープ・ブロック')face=aim;
 }else if(oppControl){
  // Goal-side jockey; the defender approaches a lane, not the opponent's body.
  const home=unit(sub([-a.goal*X,0],b)),range=clamp(1.12+speed*.09,1.12,1.48);
  const stance=add(future,mul(home,range)),fromBall=sub(a.p,b);
  const prev=a.intent,age=prev?(obs.tick-prev.tick)*H:99;
  const incoming=dot(bv,unit(sub(a.p,b)));
  const exposure=gap<1.18&&dot(fromBall,home)>.05&&(ogap>.65||incoming>.64&&gap<.94);
  const commit=prev?.phase==='challenge'&&age<.28;
  const recovering=prev?.phase==='challenge'&&age>=.28&&age<.78;
  aim=exposure?unit(sub([a.goal*X,0],b)):unit(sub(b,a.p));face=unit(sub(b,a.p));
  if(commit||exposure&&!recovering){
   const direction=unit(sub([a.goal*X,0],b));
   if(!commit)intent={phase:'challenge',tick:obs.tick,target:clampPos(sub(future,mul(direction,.42))),dir:direction};else intent=prev;
   aim=intent.dir;target=intent.target;touch=.30;kind='奪取';
  }else{target=clampPos(stance);kind=recovering?'守備・立て直し':'間合い・コース遮断';touch=0;if(recovering)intent=prev;}
  move=targetStick(a.p,target,a.profile.pace);
 }else{
  aim=choose([-.65,0,.65]);face=aim;target=clampPos(sub(future,mul(aim,.45)));
  const path=sub(target,a.p),r=sub(pred,a.p),along=dot(r,unit(path));
  if(along>0&&along<len(path)&&len(sub(r,mul(unit(path),along)))<.68){
   const t=rotate(unit(path),Math.PI/2),sgn=dot(sub(b,pred),t)>=0?1:-1;target=clampPos(add(target,mul(t,sgn*.7)));
  }
  const drive=add(mul(bv,.65),mul(sub(target,a.p),3));
  move=mul(cap(drive,clamp(.8+gap*1.9,1,a.profile.pace)),1/a.profile.pace);
  kind='ルーズボール・確保';touch=.18;
 }
 return {move:cap(move,1),aim:aim.slice(),face:face.slice(),touch,kind,observedTick:obs.tick,target,intent};
}
function manual(command,a){
 const move=cap(command?.move??[0,0],1),aim=len(command?.aim??[])>.01?unit(command.aim):[Math.cos(a.heading),Math.sin(a.heading)];
 return {move,aim,touch:clamp(command?.touch??0,0,1),kind:'手動操作',observedTick:null};
}
function swept(r,d,radius){
 const c=dot(r,r)-radius*radius,b=dot(r,d),aa=dot(d,d);
 if(c<=1e-10)return b<-1e-12?0:null;
 if(aa<1e-16||b>=0)return null;const disc=b*b-aa*c;
 if(disc<0)return null;const t=(-b-Math.sqrt(disc))/aa;return t>=0&&t<=1?t:null;
}
function bodyStep(m){
 const A=m.players;const v=A.map(a=>{
  const desire=mul(a.command.move,a.profile.pace),acc=dot(desire,a.v)<0||len(desire)<len(a.v)?a.profile.acc*1.5:a.profile.acc;
  let vel=add(a.v,cap(sub(desire,a.v),acc*H));return cap(vel,a.profile.pace);
 });
 const starts=A.map(a=>a.p.slice()),d=v.map(x=>mul(x,H)),r=sub(starts[1],starts[0]),rel=sub(d[1],d[0]),t=swept(r,rel,2*R);
 let next=starts.map((p,i)=>add(p,d[i]));
 if(t!=null){
  const at=starts.map((p,i)=>add(p,mul(d[i],t))),n=unit(sub(at[1],at[0])),vn=dot(sub(v[1],v[0]),n),ma=A[0].profile.mass,mb=A[1].profile.mass;
  if(vn<0){const j=-vn/(1/ma+1/mb),p0=add(mul(v[0],ma),mul(v[1],mb));v[0]=sub(v[0],mul(n,j/ma));v[1]=add(v[1],mul(n,j/mb));m.maxMomentumError=Math.max(m.maxMomentumError,len(sub(add(mul(v[0],ma),mul(v[1],mb)),p0)));m.bodyContacts++;}
  next=at.map((p,i)=>add(p,mul(v[i],H*(1-t))));
 }
 // Boundary is a stationary wall for the player centers, not the ball.
 for(let i=0;i<2;i++)for(let k=0;k<2;k++){const edge=(k?Y:X)-R;if(Math.abs(next[i][k])>edge){next[i][k]=Math.sign(next[i][k])*edge;if(Math.sign(v[i][k])===Math.sign(next[i][k]))v[i][k]=0;}}
 // A wall can remove the body's normal motion; prevent only residual
 // numerical interpenetration, without affecting the ball or its outcome.
 const sep=sub(next[1],next[0]),dist=len(sep);
 if(dist<2*R-1e-9){const n=unit(sep),ds=(2*R-dist)/2;
  for(let i=0;i<2;i++){const sign=i?1:-1;next[i]=add(next[i],mul(n,sign*ds));}
  m.peakPenetration=Math.max(m.peakPenetration,2*R-dist);
 }
 m.minSep=Math.min(m.minSep,len(sub(next[0],next[1])));
 for(let i=0;i<2;i++){const a=A[i];a.p=next[i];a.v=v[i];const face=len(a.command.face??a.command.aim)>.01?(a.command.face??a.command.aim):v[i];if(len(face)>.01)a.heading=wrap(a.heading+clamp(wrap(angle(face)-a.heading),-9*H,9*H));}
}
function footStep(a,ball){
 const p=a.p,q=a.command,aim=q.aim,b=v2(ball.p),bv=v2(ball.v),rel=sub(b,p),gap=len(rel),before=a.foot.slice(),radius=SHOE+.11;
 const rest=mul([Math.cos(a.heading),Math.sin(a.heading)],.19);
 const desiredBall=mul(aim,q.touch*5.0),delta=sub(desiredBall,bv),dn=len(delta),active=q.touch>.01&&ball.p[2]<.30&&gap<REACH+.30&&dn>.12;
 let target=rest,relativeVelocity=null,speed=2.7,avoid=true;
 if(a.recover>0){a.recover--;a.phase='recover';
  const away=unit(sub(before,b));if(len(sub(before,b))<radius+.14)target=sub(add(b,mul(away,radius+.15)),p);
 }else if(active){
  const n=unit(delta),predicted=add(rel,mul(bv,.035)),ready=sub(predicted,mul(n,radius+.045)),err=sub(ready,a.offset);
  const sideOK=dot(unit(sub(b,before)),n)>.87;
  if(len(err)<.095&&sideOK&&len(ready)<REACH-.005){a.phase='swing';avoid=false;
   // World velocity derived from the required change in ball velocity.
   // Contact solver, not this target, determines actual ball motion.
   const correction=mul(sub(err,mul(n,dot(err,n))),12);
   relativeVelocity=sub(add(add(bv,mul(n,clamp(dn*1.10,.15,6.1))),correction),a.v);
  }else{a.phase='ready';target=ready;speed=2.5;}
 }else{a.phase='ready';}
 if(avoid){
  target=cap(target,REACH);
  const r=sub(a.offset,rel),d=sub(target,a.offset),closest=add(r,mul(d,clamp(-dot(r,d)/Math.max(dot(d,d),1e-9),0,1)));
  if(len(closest)<radius+.028&&len(d)>.01){
   let n=unit(r);if(len(n)<.5)n=mul(aim,-1);
   const t=rotate(n,Math.PI/2),sgn=dot(sub(target,a.offset),t)>=0?1:-1;
   target=cap(add(rel,add(mul(n,radius+.075),mul(t,.19*sgn))),REACH);
  }
  relativeVelocity=cap(sub(mul(sub(target,a.offset),24),mul(a.v,.15)),speed);
 }
 const desired=cap(relativeVelocity,6.2),rv=add(a.relV,cap(sub(desired,a.relV),65*H));
 a.offset=cap(add(a.offset,mul(rv,H)),REACH);a.relV=rv;a.foot=add(p,a.offset);
 return {from:[...before,.11],to:[...a.foot,.11],velocity:mul(v3(sub(a.foot,before)),1/H)};
}
function solveContacts(ball,contacts,bc){
 const n=contacts.map(x=>x.n),u=contacts.map(x=>dot(sub(ball.v,x.velocity),x.n)),diag=1/bc.m+1/EFF,e=.10;
 const rhs=u.map(x=>-(1+e)*x),J=rhs.map(x=>Math.max(0,x/diag));
 if(n.length===2){
  const k=dot(n[0],n[1])/bc.m,det=diag*diag-k*k,a=(rhs[0]*diag-k*rhs[1])/det,b=(rhs[1]*diag-k*rhs[0])/det;
  if(a>=0&&b>=0){J[0]=a;J[1]=b;}else if(a<0){J[0]=0;J[1]=Math.max(0,rhs[1]/diag);}else{J[1]=0;J[0]=Math.max(0,rhs[0]/diag);}
 }
 return J.map((j,i)=>mul(n[i],j));
}
function ballStep(m,paths){
 let ball=m.ball,left=H,startU=0,used=new Set();
 for(let iter=0;iter<3&&left>1e-10;iter++){
  const end=B.step(ball,m.bc,left),candidates=[];
  for(let i=0;i<2;i++){
   if(used.has(i))continue;
   const p=paths[i],f0=mix(p.from,p.to,startU),r=sub(ball.p,f0),dr=sub(sub(end.p,ball.p),sub(p.to,f0));
   const u=swept(r,dr,m.bc.r+SHOE);if(u==null)continue;
   const actual=u>1e-9?B.step(ball,m.bc,left*u):ball,foot=mix(f0,p.to,u),n=unit(sub(actual.p,foot));
   if(len(n)<.99||dot(sub(actual.v,p.velocity),n)>=-1e-7)continue;
   candidates.push({i,u,n,velocity:p.velocity,foot});
  }
  if(!candidates.length){ball=end;left=0;break;}
  candidates.sort((a,b)=>a.u-b.u);const first=candidates[0],elapsed=left*first.u,group=candidates.filter(c=>Math.abs(c.u-first.u)*left<1e-7);
  if(elapsed>1e-10)ball=B.step(ball,m.bc,elapsed);
  startU+=elapsed/H;left-=elapsed;
  const single=group.length===1 ? B.strike(ball,{normal:group[0].n,velocity:group[0].velocity,mass:EFF,e:.10,mu:.75},m.bc) : null;
  const impulses=single?[single.J]:solveContacts(ball,group,m.bc);
  let sum=[0,0,0];const before=ball.v.slice();
  for(let j=0;j<group.length;j++){
   const c=group[j],J=impulses[j],a=m.players[c.i];used.add(c.i);
   if(len(J)<1e-9)continue;
   // Normal contact at the actual ball surface, using the existing ball impulse model.
   ball=single?single.ball:B.kick(ball,J,mul(c.n,-m.bc.r),m.bc);sum=add(sum,J);
   a.relV=sub(a.relV,mul(v2(J),1/EFF));a.phase='recover';a.recover=30;a.lastTouch=m.tick;a.touches++;m.contactCount[c.i]++;
   m.events.push({tick:m.tick,u:startU,actor:c.i,J:J.slice(),p:ball.p.slice(),normal:c.n.slice(),surfaceGap:len(sub(ball.p,c.foot))-(m.bc.r+SHOE)});
  }
  if(group.length>1){m.simultaneous++;m.lastTouch=null;}else m.lastTouch=group[0].i;
  m.maxMomentumError=Math.max(m.maxMomentumError,len(sub(mul(sub(ball.v,before),m.bc.m),sum)));
 }
 if(left>1e-10)ball=B.step(ball,m.bc,left);
 return ball;
}
function crossing(a,b,r){
 const candidates=[];
 for(let k=0;k<2;k++){const limit=(k?Y:X)+r;if(Math.abs(b[k])>=limit){const edge=Math.sign(b[k])*limit;const u=clamp((edge-a[k])/(b[k]-a[k]||1e-30),0,1);candidates.push({k,u,edge});}}
 candidates.sort((a,b)=>a.u-b.u||b.k-a.k);if(!candidates.length)return null;
 const c=candidates[0],p=mix(a,b,c.u);return {p,kind:c.k===0&&Math.abs(p[1])+r<=GOAL&&p[2]+r<=2.44?(c.edge>0?'goal_a':'goal_b'):'outside'};
}
function step(m,input=null,policy=null){
 if(m.outcome!=='running')return m;
 // Both actors sample the same historical world; each knows only its own
 // present proprioception and executed intent. No opponent private intent.
 // The current controlled-ball position is available only to its holder.
 if(!m.latency){m.latency={history:[],pending:[null,null],vision:24,motor:12};for(const a of m.players){const aim=[Math.cos(a.heading),Math.sin(a.heading)];a.command={move:[0,0],aim,face:aim,touch:0,kind:'準備',observedTick:null};a.intent=null;}}
 const L=m.latency;
 for(let i=0;i<2;i++){const q=L.pending[i];if(q&&q.due===m.tick){const a=m.players[i];a.command=q.command;a.intent=a.command.intent??null;L.pending[i]=null;}}
 if(m.tick%DEC===0){
  const now=observe(m);L.history.push(now);
  while(L.history.length>1&&L.history[1].tick<=m.tick-L.vision)L.history.shift();
  const past=L.history[0],order=m.reverse?[1,0]:[0,1];
  // Same conservative control predicate used by the reward observer.
  // Last touch alone is insufficient; the ball must remain controllably near.
  const gaps=now.players.map(p=>len(sub(p.p,v2(now.ball.p))));
  const k=gaps[0]<=gaps[1]?0:1;
  const holder=gaps[k]<.9&&gaps[1-k]-gaps[k]>.12&&m.lastTouch===k&&len(v2(now.ball.v))<4.4?k:null;
  for(const i of order){
   const a=m.players[i],players=past.players.map((p,j)=>j===i?now.players[i]:({...p,intent:null}));
   const ballTick=i===holder?now.tick:past.tick;
   const obs={tick:m.tick,sensedTick:past.tick,ballTick,ball:{p:i===holder?now.ball.p:past.ball.p,v:past.ball.v},players};
   const isManual=i===0&&input,base=isManual?manual(input,a):cpu(obs,i);
   const command=policy&&policy[i]&&!isManual?policy[i](obs,i,base):base;
   L.pending[i]={due:m.tick+L.motor,command:{...command,observedTick:isManual?null:past.tick,ballObservedTick:isManual?null:ballTick,decisionTick:m.tick,executeTick:m.tick+L.motor}};
  }
  m.decisions++;
 }
 const old=m.ball.p.slice();bodyStep(m);const paths=m.players.map(a=>footStep(a,m.ball));m.ball=ballStep(m,paths);m.tick++;
 const end=crossing(old,m.ball.p,m.bc.r);
 if(end){m.outcome=end.kind;m.crossing=end;}else if(m.tick>=LIMIT)m.outcome='timeout';
 if(![...m.ball.p,...m.ball.v,...m.ball.w,...m.players.flatMap(a=>[...a.p,...a.v,...a.foot,...a.relV])].every(Number.isFinite))m.outcome='invalid';
 return m;
}
function run(options){const m=create(options);while(m.outcome==='running')step(m);return m;}
root.ControllerDuel=Object.freeze({create,step,run,cpu,roundSetup,profiles,dt:H,halfX:X,halfY:Y,goalHalf:GOAL,bodyRadius:R,shoeRadius:SHOE,reach:REACH,limit:LIMIT});
})(typeof window==='object'?window:globalThis);

(function(root){
'use strict';
// Reward-based continuous residual policy, not a technique classifier.
// All features are observable at the engine decision tick and oriented
// toward the actor's attack goal. No outcome, random seed or rival policy input.
const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
const cap=v=>{const n=Math.hypot(...v);return n>1?v.map(x=>x/n):v;};
const F=17,O=4,N=F*O;
function features(obs,i){
 const a=obs.players[i],o=obs.players[1-i],s=a.goal,b=obs.ball;
 const x=(n,d)=>clip(n*s/d,-1,1),pair=(p,q,d)=>[x(p[0]-q[0],d),x(p[1]-q[1],d)];
 return [1,...pair(b.p,a.p,2),...pair(o.p,a.p,5),...pair(a.v,[0,0],5.25),...pair(o.v,[0,0],5.25),...pair(b.v,[0,0],5),x(a.p[0],6),x(a.p[1],4),Math.min(1,Math.hypot(b.p[0]-a.p[0],b.p[1]-a.p[1])/2),Math.min(1,Math.hypot(b.p[0]-o.p[0],b.p[1]-o.p[1])/2),a.lastTouch>o.lastTouch?1:a.lastTouch<o.lastTouch?-1:0,clip((obs.tick-a.lastTouch)/240,0,1)];
}
function policy(w){
 if(!Array.isArray(w)||w.length!==N||w.some(x=>!Number.isFinite(x)))throw Error('Invalid weights');
 const zero=w.every(x=>x===0);
 return (obs,i,base)=>{
  if(zero)return base;
  const f=features(obs,i);if(f.length!==F||f.some(x=>!Number.isFinite(x)))throw Error('Invalid observation');
  const y=Array.from({length:O},(_,j)=>Math.tanh(f.reduce((n,x,k)=>n+x*w[j*F+k],0)));
  const s=obs.players[i].goal;
  const move=cap([base.move[0]+s*.34*y[0],base.move[1]+s*.34*y[1]]);
  const ang=.70*y[2],c=Math.cos(ang),z=Math.sin(ang);
  const aim=[base.aim[0]*c-base.aim[1]*z,base.aim[0]*z+base.aim[1]*c];
  const touch=clip(base.touch+.20*y[3],0,1);
  // Face/intent are the unchanged prior's internal state. This is initially
  // residual learning, not a claim that the learned policy is autonomous.
  return {...base,move,aim,touch};
 };
}


'use strict';
const D=root.ControllerDuel;
const near=(a,b)=>Math.hypot(a.p[0]-b.p[0],a.p[1]-b.p[1]);
// Reward only exclusive physical contact events; simultaneous contacts have no
// artificial ordering. Goal-side bonus is once per confirmed possession spell,
// and loose-ball ticks do not reset it.
function trackTouches(events,start,players,priorOwner,tracker,r){
 for(let j=start;j<events.length;){
  const e=events[j];let end=j+1;
  while(end<events.length&&events[end].tick===e.tick&&Math.abs(events[end].u-e.u)<=1e-7)end++;
  for(let k=j;k<end;k++){const hit=events[k],p=players[hit.actor];r[hit.actor].touches++;if(p.command.touch>.85)r[hit.actor].shots++;}
  const actors=new Set(events.slice(j,end).map(hit=>hit.actor));
  if(actors.size!==1){tracker.previousTouch=null;j=end;continue;}
  const a=e.actor,p=players[a],o=players[1-a];
  if(tracker.previousTouch===a)r[a].repeatTouches++;
  if(priorOwner===a&&tracker.holder===a&&tracker.previousTouch===a&&!tracker.bonus&&p.goal*(e.p[0]-o.p[0])>0){
   r[a].goalSideFirst++;tracker.bonus=true;
  }
  tracker.previousTouch=a;j=end;
 }
}
function episode(spec,weights=null,opponent=null,reverse=false){
 const {seed,actor,types=['balanced','balanced'],round=0}=spec;
 const m=D.create({seed,types,setup:D.roundSetup(seed,round),reverse});
 const policies=[null,null];if(weights)policies[actor]=policy(weights);if(opponent)policies[1-actor]=policy(opponent);
 let old=m.ball.p.slice(),prevOwner=null,lastOwner=null,prevTouched=0;
 const r=[0,1].map(()=>({seconds:0,advance:0,retreat:0,acquired:0,lost:0,touches:0,shots:0,repeatTouches:0,goalSideFirst:0}));
 const tracker={previousTouch:null,holder:null,bonus:false};
 let guard=true,maxStep=0;
 while(m.outcome==='running'){
  D.step(m,null,policies);
  const b=m.ball,dis=m.players.map(a=>near(a,b)),k=dis[0]<=dis[1]?0:1;
  const owner=dis[k]<.9&&dis[1-k]-dis[k]>.12&&m.lastTouch===k&&Math.hypot(...b.v.slice(0,2))<4.4?k:null;
  trackTouches(m.events,prevTouched,m.players,prevOwner,tracker,r);
  if(owner!=null){
   if(tracker.holder!==owner){tracker.holder=owner;tracker.bonus=false;}
   r[owner].seconds+=D.dt;
   if(owner===prevOwner){const d=m.players[owner].goal*(b.p[0]-old[0]);r[owner].advance+=Math.max(0,d);r[owner].retreat+=Math.max(0,-d);}
   if(lastOwner!==null&&lastOwner!==owner){r[owner].acquired++;r[lastOwner].lost++;}lastOwner=owner;
  }
  maxStep=Math.max(maxStep,Math.hypot(...b.p.map((v,i)=>v-old[i])));
  if(maxStep>=.20||m.minSep<.60-1e-7||m.maxMomentumError>=1e-8||m.outcome==='invalid')guard=false;
  old=b.p.slice();prevOwner=owner;prevTouched=m.events.length;
 }
 const self=r[actor],other=r[1-actor],ownGoal=actor?'goal_b':'goal_a',oppGoal=actor?'goal_a':'goal_b';
 // Goal is a balanced terminal reward, not a target win rate. Signed
 // controlled progress prevents reward farming by repeated forward/back.
 const reward=guard?6*(Number(m.outcome===ownGoal)-Number(m.outcome===oppGoal))
  +.05*(self.advance-self.retreat+other.retreat)-.1*other.advance
  +3*(self.acquired-self.lost)
  -.05*(other.repeatTouches??0)+.2*(self.goalSideFirst??0)
  -Number(m.outcome==='outside'&&m.lastTouch===actor)*1.0:-100;
 return {spec,outcome:m.outcome,time:m.tick*D.dt,reward,self,other,guard,maxStep,minSep:m.minSep,momentum:m.maxMomentumError,lastTouch:m.lastTouch};
}

const key="pitchlab.learn."+ "96d5d9f11b2d1f110ab1a06b";
const fingerprint="96d5d9f11b2d1f110ab1a06b";

function valid(m){return !!m&&m.schema===1&&m.fingerprint===fingerprint&&Number.isInteger(m.generation)&&m.generation>=0&&m.generation<=1000000&&Array.isArray(m.weights)&&m.weights.length===N&&m.weights.every(x=>Number.isFinite(x)&&Math.abs(x)<=1)&&Number.isFinite(m.totalEpisodes)&&Number.isInteger(m.totalEpisodes)&&m.totalEpisodes>=0}
function initial(){return {schema:1,fingerprint,generation:0,totalEpisodes:0,weights:Array(N).fill(0),last:null}}
root.PitchLabLearning=Object.freeze({N,policy,features,episode,valid,initial,fingerprint});
})(globalThis);
