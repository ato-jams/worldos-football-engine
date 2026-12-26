"""Whole-source, action-neutral motion intervals. Source coordinates remain authoritative.

Each track is classified independently for every observed period frame.
Sliding windows never cross missing source/player samples or half boundaries.
All categories are measured proxies, not semantic actions, contact or intent.
"""
import argparse, gzip, hashlib, io, json, math, shutil
from collections import Counter, deque
from pathlib import Path
from collect import sha, write
from full_match import catalog, source_stream, finite, xy, compact, context

SCHEMA = "pitchlab-motion-detection/v1"
METHOD = "whole-source-kinematic-proxies-v1"
RULES = {
    "velocity_window_s": .2, "still_max_m_s": .45, "fast_min_m_s": 5.,
    "turn_min_speed_m_s": 1., "turn_min_deg": 35.,
    "acceleration_min_m_s2": 2., "joint_error_max_cm": 30.,
    "shoulder_width_min_m": .15, "shoulder_turn_min_deg": 25.,
    "torso_length_min_m": .15, "torso_lean_min_deg": 45.,
    "foot_stationary_max_m_s": .5, "foot_moving_min_m_s": 1.2, "body_translation_for_foot_proxy_m_s": 1.,
    "ball_velocity_change_min_m_s": 2., "joint_ball_xy_max_m": .6,
    "player_center_ball_xy_max_m": 1.5,
    "interval_min_s_for_review": .12
}
CHANNELS = ("locomotion","velocity_change","movement_direction_change","shoulder_axis_change",
            "torso_lean","left_foot_motion","right_foot_motion","ball_interaction")
POSE_JOINTS = ("neck","midHip","lShoulder","rShoulder","lHeel","lBigToe","rHeel","rBigToe",
               "lAnkle","rAnkle","lSmallToe","rSmallToe","lWrist","rWrist","nose","lKnee","rKnee",
               "lElbow","rElbow","lHip","rHip","lThumb","rThumb","lPinky","rPinky","lEar","rEar","lEye","rEye")
UNKNOWN="unknown"
def sub(a,b): return tuple(x-y for x,y in zip(a,b))
def mag(v): return math.hypot(*v)
def angle(a,b):
    n=mag(a)*mag(b)
    if n<=1e-9:return None
    return math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(a,b))/n))))
def avg(a,b):return tuple((x+y)/2 for x,y in zip(a,b))
def velocity(a,b,fps,w):return tuple(v*fps/w for v in sub(b,a))
def quality_joint(joints,name):
    j=joints.get(name)
    if not isinstance(j,dict):return None
    v=j.get("xyz");e=j.get("p90_mae_cm")
    if not isinstance(v,list) or len(v)!=3 or not all(finite(x) for x in v) or not finite(e) or not 0<=e<=RULES["joint_error_max_cm"]:return None
    return tuple(v),e
def normalized(row,roster,kind):
    p=int(row["period"]);f=int(row["frame"]);pos=row.get("possession") or {};b=row.get("ball_data") or {}
    ps={}
    for item in row.get("player_data") or []:
        pid=str(item["player_id"])
        if pid in ps:raise ValueError("duplicate player frame")
        info=roster.setdefault(pid,dict(team="unknown",role="unknown",role_source="not in lineup"))
        detected=bool(item.get("is_detected"))
        point=xy(item) if detected else None
        j=(item.get("joints") or {}) if detected and kind=="pose" else {}
        j={k:v for k in POSE_JOINTS if (v:=quality_joint(j,k)) is not None}
        ps[pid]=(point,j,context(pid,info["team"],pos,roster))
    return (p,f,xy(b) if b.get("is_detected") else None,ps)
def pv(row,pid):
    return row[3].get(pid,(None,{},UNKNOWN))[0] if row else None
def joints(row,pid):
    return row[3].get(pid,(None,{},UNKNOWN))[1] if row else {}
def foot(j,side):
    heel,toe=j.get(side+"Heel"),j.get(side+"BigToe")
    return avg(heel[0][:2],toe[0][:2]) if heel and toe else None
def shoulder(j):
    a,b=j.get("lShoulder"),j.get("rShoulder")
    if not a or not b:return None
    v=sub(b[0][:2],a[0][:2])
    return v if mag(v)>=RULES["shoulder_width_min_m"] else None
def samples_valid(rows,get):
    return all(r is not None and get(r) is not None for r in rows)
def sample_features(rows,pid,fps,w,kind,ball_signal):
    c=rows[w];point,j,ctx=c[3].get(pid,(None,{},UNKNOWN))
    past=rows[:w+1];future=rows[w:]
    def U(reason):return (reason,None,None)
    result={}
    a=b=None
    if point is not None and samples_valid(past,lambda r:pv(r,pid)):
        a=velocity(pv(past[0],pid),point,fps,w)
        speed=mag(a)
        result["locomotion"]=("near_stationary" if speed<=RULES["still_max_m_s"] else "fast_translation" if speed>=RULES["fast_min_m_s"] else "translation",speed,None)
    else:result["locomotion"]=U("unknown_xy_window")
    if point is not None and samples_valid(future,lambda r:pv(r,pid)):
        b=velocity(point,pv(future[-1],pid),fps,w)
    if a is not None and b is not None:
        accel=(mag(b)-mag(a))*fps/w
        result["velocity_change"]=("speed_increase" if accel>=RULES["acceleration_min_m_s2"] else "speed_decrease" if accel<=-RULES["acceleration_min_m_s2"] else "near_constant_speed",accel,None)
        if min(mag(a),mag(b))>=RULES["turn_min_speed_m_s"]:
            d=angle(a,b)
            result["movement_direction_change"]=("direction_change" if d>=RULES["turn_min_deg"] else "direction_stable",d,None)
        else:result["movement_direction_change"]=U("unknown_low_speed")
    else:
        result["velocity_change"]=U("unknown_xy_window")
        result["movement_direction_change"]=U("unknown_xy_window")
    for k in ("shoulder_axis_change","torso_lean","left_foot_motion","right_foot_motion"):
        result[k]=U("unknown_no_joint_source" if kind!="pose" else "unknown_joint_evidence")
    if kind=="pose":
        if samples_valid(past,lambda r:shoulder(joints(r,pid))):
            d=angle(shoulder(joints(past[0],pid)),shoulder(j))
            result["shoulder_axis_change"]=("shoulder_axis_turn" if d>=RULES["shoulder_turn_min_deg"] else "shoulder_axis_stable",d,{"shoulder_l_to_r_axis_deg":math.degrees(math.atan2(*reversed(shoulder(j))))})
        neck,hip=j.get("neck"),j.get("midHip")
        if neck and hip:
            v=sub(neck[0],hip[0])
            if mag(v)>=RULES["torso_length_min_m"]:
                d=math.degrees(math.atan2(mag(v[:2]),abs(v[2])))
                result["torso_lean"]=("large_torso_lean" if d>=RULES["torso_lean_min_deg"] else "smaller_torso_lean",d,None)
        for side,name in (("l","left_foot_motion"),("r","right_foot_motion")):
            if samples_valid(past,lambda r:foot(joints(r,pid),side)):
                v=mag(velocity(foot(joints(past[0],pid),side),foot(j,side),fps,w))
                state="foot_xy_near_stationary" if v<=RULES["foot_stationary_max_m_s"] else "foot_xy_moving" if v>=RULES["foot_moving_min_m_s"] else "foot_xy_intermediate"
                if state=="foot_xy_near_stationary" and a is not None and mag(a)>=RULES["body_translation_for_foot_proxy_m_s"]:
                    state="foot_xy_near_stationary_while_body_translates"
                result[name]=(state,v,{"body_xy_speed_m_s":mag(a) if a is not None else None,"foot_ground_contact":"unknown"})
    if ball_signal is None:
        result["ball_interaction"]=U("unknown_ball_velocity_window")
    elif point is None and not j:
        result["ball_interaction"]=U("unknown_player_observation")
    else:
        delta=ball_signal["velocity_change_m_s"];ball=c[2]
        if delta<RULES["ball_velocity_change_min_m_s"]:
            result["ball_interaction"]=("no_large_ball_velocity_change",delta,None)
        elif kind=="pose":
            nearest=sorted((mag(sub(v[:2],ball)),name,err) for name,(v,err) in j.items())
            near=[(d,k,e) for d,k,e in nearest if d<=RULES["joint_ball_xy_max_m"]]
            if near:
                d,k,e=near[0]
                result["ball_interaction"]=("joint_xy_proximity_and_ball_velocity_change_candidate",delta,
                    {**ball_signal,"nearest_observed_joint":k,"joint_ball_xy_m":d,"joint_p90_mae_cm":e,"near_joint_names":[k for _,k,_ in near],
                     "observed_joint_count":len(j),"actual_contact":"unknown"})
            elif point is not None and mag(sub(point,ball))>RULES["player_center_ball_xy_max_m"] and len(j)>=len(POSE_JOINTS):
                result["ball_interaction"]=("no_observed_joint_near_ball",delta,None)
            else:result["ball_interaction"]=U("unknown_joint_proximity_or_missing_joints")
        else:
            d=mag(sub(point,ball))
            if d<=RULES["player_center_ball_xy_max_m"]:
                result["ball_interaction"]=("player_center_xy_proximity_and_ball_velocity_change_candidate",delta,
                    {**ball_signal,"player_center_ball_xy_m":d,"actual_contact":"unknown","body_part":"unknown"})
            else:result["ball_interaction"]=("no_player_center_proximity_signal",delta,None)
    return result,ctx

def ball_change(rows,fps,w):
    if not samples_valid(rows,lambda r:r[2]):return None
    a=velocity(rows[0][2],rows[w][2],fps,w);b=velocity(rows[w][2],rows[-1][2],fps,w)
    return dict(velocity_change_m_s=mag(sub(b,a)),pre_speed_m_s=mag(a),post_speed_m_s=mag(b),direction_change_deg=angle(a,b))

class Segmenter:
    """Store run-length intervals without losing sample coverage or joining gaps."""
    def __init__(self,emit,fps,w):
        self.emit=emit;self.fps=fps;self.w=w;self.active={};self.counts=Counter();self.sample_counts=Counter()
        self.known_counts=Counter();self.candidate_counts=Counter();self.gk_candidate_counts=Counter();self.boundary_counts=Counter()
    def end(self,key):
        s=self.active.pop(key,None)
        if s is None:return
        s["samples"]=s["end_frame"]-s["start_frame"]+1
        s["duration_s"]=s["samples"]/self.fps
        s["review_duration_met"]=s["samples"]>=math.ceil(RULES["interval_min_s_for_review"]*self.fps)
        self.counts[s["channel"]]+=1
        prior=s.pop("previous_stable_state",None)
        if prior and s["review_duration_met"]:
            state=s["state"];channel=s["channel"];boundary=None
            if channel=="locomotion":
                if prior=="near_stationary" and state in ("translation","fast_translation"):boundary="translation_onset_proxy"
                elif state=="near_stationary" and prior in ("translation","fast_translation"):boundary="translation_end_proxy"
            elif channel in ("left_foot_motion","right_foot_motion"):
                if prior=="foot_xy_moving" and state.startswith("foot_xy_near_stationary"):boundary="foot_xy_settling_proxy"
                elif state=="foot_xy_moving" and prior.startswith("foot_xy_near_stationary"):boundary="foot_xy_motion_onset_proxy"
            if boundary:
                s["boundary"]=dict(type=boundary,frame=s["start_frame"],previous_state=prior)
                self.boundary_counts[boundary]+=1
        if s["state"].endswith("_candidate"):
            self.candidate_counts[s["channel"]]+=1
            if s["role"]=="gk":self.gk_candidate_counts[s["channel"]]+=1
        self.emit(s)
    def sample(self,p,f,pid,role,ctx,channel,state,metric,evidence):
        key=(pid,channel)
        s=self.active.get(key);previous_stable_state=None
        if s and (s["period"]!=p or s["end_frame"]+1!=f or s["state"]!=state or s["context"]!=ctx or s["role"]!=role):
            if s["period"]==p and s["end_frame"]+1==f and s["state"]!=state and s["end_frame"]-s["start_frame"]+1>=math.ceil(RULES["interval_min_s_for_review"]*self.fps):
                previous_stable_state=s["state"]
            self.end(key);s=None
        if s is None:
            s=dict(period=p,player_id=pid,role=role,context=ctx,channel=channel,state=state,start_frame=f,end_frame=f,
                   metric_min=metric,metric_max=metric,peak_frame=f if metric is not None else None,
                   peak_evidence=evidence,previous_stable_state=previous_stable_state)
            self.active[key]=s
        else:
            s["end_frame"]=f
            if metric is not None:
                s["metric_min"]=min(s["metric_min"],metric)
                if metric>s["metric_max"]:
                    s["metric_max"]=metric;s["peak_frame"]=f;s["peak_evidence"]=evidence
        self.sample_counts[channel]+=1
        if not state.startswith("unknown"):self.known_counts[channel]+=1
    def close_absent(self,ids):
        for k in list(self.active):
            if k[0] not in ids:self.end(k)
    def finish(self):
        for k in list(self.active):self.end(k)

class ChunkWriter:
    """Anonymize raw IDs after source roster is complete. Bounded gzip chunks."""
    def __init__(self,path,limit=100000):
        self.path=path;self.limit=limit;self.n=0;self.tmp=path/"segments.partial.jsonl";self.out=self.tmp.open("w",encoding="utf-8")
    def emit(self,obj):
        self.out.write(json.dumps(compact(obj),separators=(",",":"),allow_nan=False)+"\n");self.n+=1
    def finish(self,anon):
        self.out.close()
        result=[];raw=gz=out=None;n=0;filename=None
        def close():
            if out is not None:
                out.close();gz.close();raw.close()
                result.append(dict(path=filename,sha256=sha(self.path/filename),records=n))
        try:
            with self.tmp.open(encoding="utf-8") as f:
                for line in f:
                    if out is None or n>=self.limit:
                        close();filename=f"segments-{len(result):04}.jsonl.gz";n=0
                        raw=(self.path/filename).open("wb");gz=gzip.GzipFile(filename="",fileobj=raw,mode="wb",mtime=0);out=io.TextIOWrapper(gz,encoding="utf-8")
                    v=json.loads(line);v["player_id"]=anon[v["player_id"]]
                    out.write(json.dumps(v,separators=(",",":"),allow_nan=False)+"\n");n+=1
            close()
        finally:self.tmp.unlink(missing_ok=True)
        return result

def detect(rows,roster,fps,kind,emit):
    w=max(1,round(RULES["velocity_window_s"]*fps));window=deque([None]*w,maxlen=2*w+1)
    seg=Segmenter(emit,fps,w)
    counts=Counter();other=Counter();periods=Counter();bounds={};last={};prior=None
    def consume():
        if len(window)!=2*w+1 or window[w] is None:return
        q=list(window);p,f,ball,ps=q[w];signal=ball_change(q,fps,w)
        counts["processed_frames"]+=1
        if ball is not None:counts["ball_observed_xy_frames"]+=1
        if signal is not None:counts["ball_velocity_window_frames"]+=1
        if signal is not None and signal["velocity_change_m_s"]>=RULES["ball_velocity_change_min_m_s"]:counts["ball_large_velocity_change_frames"]+=1
        ids=set(ps);seg.close_absent(ids)
        near_players=0
        for pid,(point,j,ctx) in ps.items():
            role=roster[pid]["role"];counts["source_player_frames"]+=1
            if point is not None:
                counts["player_observed_xy_frames"]+=1
                if role=="gk":counts["gk_observed_xy_frames"]+=1
            if role=="gk":counts["gk_source_player_frames"]+=1
            features,ctx=sample_features(q,pid,fps,w,kind,signal)
            for channel,(state,metric,evidence) in features.items():
                if channel=="ball_interaction" and state.endswith("_candidate"):
                    counts["contact_candidate_player_frames"]+=1;near_players+=1
                    if role=="gk":counts["gk_contact_candidate_player_frames"]+=1
                seg.sample(p,f,pid,role,ctx,channel,state,metric,evidence)
        if near_players>1:counts["multiple_player_candidate_frames"]+=1
    def flush():
        for _ in range(w):
            window.append(None);consume()
        window.clear();window.extend([None]*w);seg.finish()
    for row in rows:
        counts["source_rows"]+=1
        if row.get("period") not in (1,2,"1","2"):
            other[str(row.get("period")) if row.get("period") is not None else "unknown"]+=1;continue
        p,f=int(row["period"]),int(row["frame"])
        if p in last and f<=last[p]:raise ValueError("duplicate/nonmonotonic frame")
        if prior is not None and (p!=prior[0] or f!=prior[1]+1):
            flush();counts["source_discontinuities"]+=1
        last[p]=f;prior=(p,f);periods[p]+=1;bounds.setdefault(p,[f,f])[1]=f
        window.append(normalized(row,roster,kind));consume()
    flush()
    if not counts["processed_frames"] or counts["processed_frames"]!=sum(periods.values()):raise ValueError("frame accounting mismatch")
    for k in CHANNELS:
        if seg.sample_counts[k]!=counts["source_player_frames"]:raise ValueError("player-channel accounting mismatch")
    return dict(**{k:counts[k] for k in ("source_rows","processed_frames","source_player_frames","player_observed_xy_frames","gk_source_player_frames","gk_observed_xy_frames","ball_observed_xy_frames","ball_velocity_window_frames","ball_large_velocity_change_frames","contact_candidate_player_frames","gk_contact_candidate_player_frames","multiple_player_candidate_frames","source_discontinuities")},
        other_period_rows=dict(other),period_frames={str(k):v for k,v in periods.items()},observed_bounds={str(k):v for k,v in bounds.items()},
        channel_samples=dict(seg.sample_counts),channel_known_samples={k:seg.known_counts[k] for k in CHANNELS},channel_segments=dict(seg.counts),
        contact_candidate_intervals=seg.candidate_counts["ball_interaction"],gk_contact_candidate_intervals=seg.gk_candidate_counts["ball_interaction"],boundary_counts=dict(seg.boundary_counts))

def read_corpus(root):
    v=json.loads((root/"index.json").read_text())
    if v["schema"]!="pitchlab-match-corpus/v1":raise ValueError("invalid source corpus")
    return {e["source_id"]:e for e in v["entries"]}
def process(spec,entry,root,cache,dest):
    sid=spec["id"];mp=root/"sources"/sid/"manifest.json"
    if entry["manifest"]!=f"sources/{sid}/manifest.json" or sha(mp)!=entry["manifest_sha256"]:raise ValueError("source manifest mismatch")
    m=json.loads(mp.read_text())
    if m["source_id"]!=sid or m["kind"]!=spec["kind"] or m["fps"]!=spec["fps"]:raise ValueError("source identity mismatch")
    rows,bounds,roster,prov,notes=source_stream(spec,cache)
    if prov!=m["source_files"]:raise ValueError("source files differ from corpus")
    dest.mkdir(parents=True,exist_ok=True);writer=ChunkWriter(dest)
    try:
        summary=detect(rows,roster,spec["fps"],spec["kind"],writer.emit)
    except BaseException:
        writer.out.close();raise
    anon={pid:f"P{i+1:03}" for i,pid in enumerate(sorted(roster))}
    roles={anon[pid]:roster[pid] for pid in sorted(roster)}
    if roles!=m["roster"]:raise ValueError("source roster mismatch")
    for a,b in (("source_rows","source_rows"),("processed_frames","period_frames"),
                ("player_observed_xy_frames","player_observed_xy_frames"),("gk_observed_xy_frames","gk_observed_xy_frames"),
                ("ball_observed_xy_frames","ball_observed_xy_frames"),("gk_source_player_frames","gk_source_player_frames")):
        if summary[a]!=m["summary"][b]:raise ValueError("source frame coverage mismatch: "+a)
    if summary["other_period_rows"]!=m["summary"]["other_period_rows"]:raise ValueError("period exclusions differ")
    chunks=writer.finish(anon)
    if sum(x["records"] for x in chunks)!=sum(summary["channel_segments"].values()):raise ValueError("interval accounting mismatch")
    write(dest/"manifest.json",dict(schema=SCHEMA,method=METHOD,source_id=sid,kind=spec["kind"],fps=spec["fps"],
        corpus_manifest_sha256=entry["manifest_sha256"],source_files=prov,roster=roles,source_periods=m["summary"]["periods"],
        channel_units=dict(locomotion="m/s",velocity_change="m/s^2",movement_direction_change="deg",shoulder_axis_change="deg",torso_lean="deg",
            left_foot_motion="m/s",right_foot_motion="m/s",ball_interaction="m/s velocity-vector change"),
        rules=RULES,window_frames=max(1,round(RULES["velocity_window_s"]*spec["fps"])),summary=summary,chunks=chunks,
        limits=["uncalibrated thresholds, video estimates; source XY may be provider-interpolated",
                "foot XY stationarity/movement is neither ground contact nor flight; absolute ground height unavailable",
                "shoulder axis is not confirmed facing; pelvis is not whole-body center of mass",
                "ball velocity change and XY proximity are not confirmed contact, save, body part or intent",
                "all candidates retained including simultaneous competing players; do not count as actual actions",
                "intervals split on context, unknown, missing and period boundaries; no gap interpolation",
                "raw coordinates are in pinned source files, not in the intervals; center frame plus window identifies evidence"]))
    print(f"{sid}: {summary['processed_frames']} frames; {sum(summary['channel_segments'].values())} intervals; {summary['contact_candidate_intervals']} proximity candidates; GK {summary['gk_contact_candidate_intervals']}")
def build_index(root,corpus):
    source_entries=read_corpus(corpus);entries=[]
    for folder in sorted((root/"sources").glob("*")):
        p=folder/"manifest.json"
        if not p.is_file():continue
        m=json.loads(p.read_text());sid=folder.name
        if m["schema"]!=SCHEMA or m["method"]!=METHOD or m["source_id"]!=sid or sid not in source_entries or m["corpus_manifest_sha256"]!=source_entries[sid]["manifest_sha256"]:raise ValueError("detection manifest mismatch")
        for i,c in enumerate(m["chunks"]):
            if c["path"]!=f"segments-{i:04}.jsonl.gz" or sha(folder/c["path"])!=c["sha256"]:raise ValueError("interval chunk hash mismatch")
        entries.append(dict(source_id=sid,kind=m["kind"],fps=m["fps"],manifest=f"sources/{sid}/manifest.json",
                            manifest_sha256=sha(p),corpus_manifest_sha256=m["corpus_manifest_sha256"],summary=m["summary"],chunk_count=len(m["chunks"])))
    write(root/"index.json",dict(schema=SCHEMA,method=METHOD,rules=RULES,entries=entries))
def collect(kind,cache,corpus,existing,stage,progress):
    cache.mkdir(parents=True,exist_ok=True);stage.mkdir(parents=True,exist_ok=True)
    entries=read_corpus(corpus);errors=[];success=None
    for spec in [s for s in catalog() if s["kind"]==kind and s["id"] in entries and not (existing/"sources"/s["id"]/"manifest.json").is_file()][:3]:
        sid=spec["id"];p=stage/"sources"/sid
        try:
            process(spec,entries[sid],corpus,cache,p);success=sid;break
        except (ValueError,KeyError,TypeError,OSError) as e:
            shutil.rmtree(p,ignore_errors=True);errors.append(dict(source_id=sid,error=str(e)[:400]));print(f"::warning::{sid}: {e}")
    write(progress,dict(kind=kind,source_id=success,progress=success is not None,errors=errors))
if __name__=="__main__":
    p=argparse.ArgumentParser();s=p.add_subparsers(dest="cmd",required=True)
    c=s.add_parser("collect");c.add_argument("--kind",choices=["pose","tracking","metrica"],required=True)
    for k in ("cache","corpus","existing","stage","progress"):c.add_argument("--"+k,type=Path,required=True)
    i=s.add_parser("index");i.add_argument("--root",type=Path,required=True);i.add_argument("--corpus",type=Path,required=True)
    a=p.parse_args()
    if a.cmd=="collect":collect(a.kind,a.cache,a.corpus,a.existing,a.stage,a.progress)
    else:build_index(a.root,a.corpus)
