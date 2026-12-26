"""Versioned GK motion indicators from published, hash-checked replay data.

Never infer a hand/foot contact in 3D: player Z is relative, ball Z pitch-based.
Rules are conservative heuristic *candidates*, not adjudicated play labels.
"""
import argparse, hashlib, json, math
from pathlib import Path
from collect import sha, write
SCHEMA='pitchlab-gk-analysis/v1'
METHOD='gk-motion-heuristics-v1'
RULES={
    'joint_error_max_cm':50, 'torso_lean_deg':60, 'torso_consecutive_frames':3,
    'pelvis_lateral_displacement_m':.35, 'pelvis_displacement_m':.45,
    'pelvis_lookback_frames':15, 'contact_xy_max_m':.55,
    'body_part_separation_margin_m':.12, 'catch_both_wrists_xy_max_m':.75,
    'catch_follow_frames':6, 'catch_relative_speed_max_m_s':1.5,
    'velocity_window_frames':4, 'ball_incoming_min_m_s':2,
    'ball_velocity_change_min_m_s':2, 'ball_direction_change_min_deg':35,
    'deflection_separation_m':1.0}
HANDS=('lWrist','rWrist')
FEET=('lAnkle','rAnkle','lHeel','rHeel','lBigToe','rBigToe','lSmallToe','rSmallToe')
def finite(v):return type(v) in (float,int) and math.isfinite(v)
def xy(v):return v[:2] if isinstance(v,list) and len(v)>=2 and all(finite(x) for x in v[:2]) else None
def norm(v):return math.hypot(*v)
def sub(a,b):return [x-y for x,y in zip(a,b)]
def dist(a,b):return norm(sub(a,b))
def roundval(x):return round(x,4) if x is not None and math.isfinite(x) else None
def angle(a,b):
    n=norm(a)*norm(b)
    return math.degrees(math.acos(max(-1,min(1,sum(x*y for x,y in zip(a,b))/n)))) if n>1e-9 else None
def longest_run(indices):
    result=[];cur=[]
    for i in indices:
        if cur and i!=cur[-1]+1:cur=[]
        cur.append(i)
        if len(cur)>len(result):result=cur.copy()
    return result
def classify(item, data):
    s=item['source'];pid=item['record']['playId'];fps=data['fps'];frames=data['frames']
    if not isinstance(frames,list) or not frames or fps not in (10,25) or len(frames)!=s['frames'][1]-s['frames'][0]+1 or any(r[0]!=s['frames'][0]+i for i,r in enumerate(frames)) or not s['frames'][0]<=s['base']<=s['frames'][1]:
        raise ValueError('invalid replay time series '+pid)
    pose_mode=data.get('kind')!='tracks'
    if pose_mode and (fps!=25 or not isinstance(data.get('joints'),list)):raise ValueError('invalid pose schema')
    if not pose_mode and fps!=(25 if pid.startswith('MET-') else 10):raise ValueError('invalid tracking frequency')
    base=s['base'];shot=s['shot_frame'];shot=(5*shot+1)//2 if pose_mode else shot
    lookup={r[0]:r for r in frames};joint_ids={k:i for i,k in enumerate(data.get('joints',[]))}
    def point(f,k):
        r=lookup.get(f)
        if not r:return None
        p=r[3].get('P1');idx=joint_ids.get(k)
        if idx is None or not isinstance(p,list) or idx>=len(p):return None
        v=p[idx]
        return v if isinstance(v,list) and len(v)>=4 and all(finite(x) for x in v[:4]) and 0<=v[3]<=RULES['joint_error_max_cm'] else None
    def ball(f):
        r=lookup.get(f);return xy(r[2]) if r else None
    def keeper(f):
        r=lookup.get(f)
        if not r:return None
        return xy(point(f,'midHip')) if pose_mode else xy(r[3].get('P1'))
    def tilt(f):
        a,b=point(f,'neck'),point(f,'midHip')
        if a is None or b is None:return None
        v=sub(a[:3],b[:3]);return math.degrees(math.atan2(norm(v[:2]),abs(v[2]))) if norm(v)>=.15 else None
    def part(f,group):
        b=ball(f)
        if b is None:return []
        return sorted((dist(v[:2],b),v[3]/100,k) for k in group if (v:=point(f,k)) is not None)
    def velocity(f,offset):
        if any(ball(n) is None for n in range(min(f,f+offset),max(f,f+offset)+1)):return None
        return [v*fps/offset for v in sub(ball(f+offset),ball(f))]
    def change(f):
        n=RULES['velocity_window_frames'];a,b=velocity(f,-n),velocity(f,n)
        if a is None or b is None:return None
        theta=angle(a,b);delta=dist(a,b)
        if norm(a)<RULES['ball_incoming_min_m_s'] or delta<RULES['ball_velocity_change_min_m_s']:return None
        return {'pre_speed_m_s':roundval(norm(a)),'post_speed_m_s':roundval(norm(b)),'direction_change_deg':roundval(theta),'velocity_change_m_s':roundval(delta)}
    def dominates(p,q):
        # Compare the *nearest observed* part in each group with their p90 error scale.
        # This does not bound ball XY error and is not proof of contact.
        return bool(p and q and p[0][0]<=RULES['contact_xy_max_m'] and p[0][0]+p[0][1]+RULES['body_part_separation_margin_m'] < q[0][0]-q[0][1])
    first,last=s['frames'];start=max(first,shot-math.ceil(.08*fps));end=min(last,base+math.ceil(.5*fps))
    posture_range=range(max(first,shot-math.ceil(.5*fps)),min(last,base+math.ceil(.8*fps))+1)
    action={'label':'unknown','frame':None,'reason':'joint_or_ball_evidence_insufficient'}
    posture={'label':'unknown','frame':None,'reason':'not_enough_qualifying_motion_evidence'}
    m={'sample_count':len(frames),'ball_xy_samples':sum(ball(f) is not None for f in lookup),'keeper_xy_samples':sum(keeper(f) is not None for f in lookup),
       'paired_xy_samples':sum(ball(f) is not None and keeper(f) is not None for f in lookup),'max_torso_lean_deg':None,'min_wrist_ball_xy_m':None,'min_foot_ball_xy_m':None}
    if not pose_mode:
        posture['reason']=action['reason']='horizontal_tracking_only_no_joints'
    else:
        angles={f:tilt(f) for f in posture_range};valid=[a for a in angles.values() if a is not None]
        m['max_torso_lean_deg']=roundval(max(valid)) if valid else None
        for f in posture_range:
            a=angles[f]
            if a is None or a<RULES['torso_lean_deg']:continue
            run=range(f,f+RULES['torso_consecutive_frames'])
            if any(angles.get(n) is None or angles[n]<RULES['torso_lean_deg'] for n in run):continue
            q=keeper(f)
            if q is None:continue
            before=[(abs(q[1]-p[1]),dist(q,p),n) for n in range(max(first,f-RULES['pelvis_lookback_frames']),f) if (p:=keeper(n)) is not None]
            eligible=[v for v in before if v[0]>=RULES['pelvis_lateral_displacement_m'] and v[1]>=RULES['pelvis_displacement_m']]
            if eligible:
                lat,d,n=max(eligible)
                posture={'label':'diving_candidate','frame':f,'reason':'sustained_torso_lean_and_lateral_pelvis_motion','evidence':{'from_frame':n,'torso_lean_deg':roundval(a),'lateral_displacement_m':roundval(lat),'pelvis_displacement_m':roundval(d),'direction_pitch_y':1 if q[1]>keeper(n)[1] else -1}}
                break
        candidates=[];wr=[];ft=[]
        for f in range(start,end+1):
            hands,feet=part(f,HANDS),part(f,FEET)
            if hands:wr.append(hands[0][0])
            if feet:ft.append(feet[0][0])
            # Require both body-part groups sufficiently complete; do not compare
            # a visible wrist to an absent/partially observed foot group.
            if len(hands)!=len(HANDS) or not all(any(k.startswith(side) for _,_,k in feet) for side in ('l','r')):continue
            dv=change(f)
            if dv is None:continue
            if dominates(feet,hands):
                candidates.append((f,'foot_save_candidate','foot_xy_proximity_and_ball_velocity_change',feet[0],hands[0],dv))
            elif dominates(hands,feet):
                hand_key=hands[0][2];n=RULES['catch_follow_frames'];follow=[]
                for t in range(f,f+n):
                    w=part(t,HANDS);p=point(t,hand_key);b=ball(t)
                    if len(w)!=2 or p is None or b is None or max(z[0] for z in w)>RULES['catch_both_wrists_xy_max_m']:break
                    follow.append(sub(b,p[:2]))
                catch=len(follow)==n and dist(follow[-1],follow[0])*fps/(n-1)<=RULES['catch_relative_speed_max_m_s']
                later=part(f+RULES['velocity_window_frames']*2,HANDS)
                if catch:
                    candidates.append((f,'catching_candidate','both_wrists_near_ball_and_ball_follows_hand_xy',hands[0],feet[0],dv))
                elif (later and later[0][0]>=RULES['deflection_separation_m'] and dv['post_speed_m_s']>=1.5 and dv['direction_change_deg'] is not None and dv['direction_change_deg']>=RULES['ball_direction_change_min_deg']):
                    candidates.append((f,'hand_deflection_candidate','wrist_xy_proximity_ball_direction_change_and_separation',hands[0],feet[0],dv))
        m['min_wrist_ball_xy_m']=roundval(min(wr)) if wr else None
        m['min_foot_ball_xy_m']=roundval(min(ft)) if ft else None
        labels={c[1] for c in candidates}
        if len(labels)==1:
            f,label,reason,p,q,dv=min(candidates,key=lambda c:(c[3][0],abs(c[0]-base),c[0]))
            action={'label':label,'frame':f,'reason':reason,'evidence':{'closest_joint':p[2],'joint_ball_xy_m':roundval(p[0]),'joint_p90_error_cm':roundval(p[1]*100),'other_part_xy_m':roundval(q[0]),**dv}}
        elif len(labels)>1:action['reason']='conflicting_candidate_signals'
        elif wr or ft:action['reason']='no_unambiguous_xy_motion_signal'
    return {'playId':pid,'source_evidence':s['gk_evidence'],'fps':fps,'base_frame':base,'source_frames':s['frames'],'shot_frame_source':s['shot_frame'],'replay_sha256':item['replay_sha256'],'method':METHOD,'posture':posture,'contact_action':action,
            'punching_vs_open_hand':'unknown_not_observable','metrics':m,
            'limitations':['not_confirmed_contact_or_save','player_z_relative_ball_z_in_pitch_frame','horizontal_proximity_only','heuristic_thresholds_not_calibrated','punching_vs_open_hand_not_observable']}

def analyze(output):
    index=json.loads((output/'index.json').read_text());path=output/'gk-analysis-v1'/'index.json'
    prior=json.loads(path.read_text()) if path.exists() else dict(schema=SCHEMA,method=METHOD,items=[])
    if prior['schema']!=SCHEMA or prior['method']!=METHOD:raise ValueError('unexpected analysis version')
    known={i['playId']:i for i in prior['items']}
    if len(known)!=len(prior['items']):raise ValueError('duplicate analysis IDs')
    fresh=[];seen=set()
    for batch in index['batches']:
        if batch.get('specialist')!='gk':continue
        bp=output/'batches'/f"{batch['id']}.json"
        if sha(bp)!=batch['sha256']:raise ValueError('GK batch checksum mismatch')
        payload=json.loads(bp.read_text())
        if payload['batch_id']!=batch['id'] or len(payload['items'])!=batch['count']:raise ValueError('GK batch metadata mismatch')
        for item in payload['items']:
            pid=item['record']['playId'];seen.add(pid)
            if pid in known:
                if known[pid]['replay_sha256']!=item['replay_sha256'] or known[pid]['batch_sha256']!=batch['sha256']:raise ValueError('source changed: '+pid)
                continue
            rp=output/item['replay_path']
            if item['replay_path']!=f'replays/{pid}.json' or sha(rp)!=item['replay_sha256']:raise ValueError('replay checksum mismatch: '+pid)
            row=classify(item,json.loads(rp.read_text()))
            row.update(batch_id=batch['id'],batch_sha256=batch['sha256'])
            fresh.append(row)
    if set(known)-seen:raise ValueError('prior analysis inputs removed')
    if fresh or not path.exists():write(path,dict(schema=SCHEMA,method=METHOD,rules=RULES,items=prior['items']+fresh))
    print(f'GK derived analysis: {len(fresh)} new; {len(known)+len(fresh)} total; originals unchanged.')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();analyze(a.output)
