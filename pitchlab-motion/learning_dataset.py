"""Build action-label-free, masked, match-disjoint sequential learning data.

The pinned original is authoritative. NPZ files are materialized per source,
with one core ownership per source frame and overlapping history/target context.
No interpolation, semantic action labels, controls, or inferred contacts.
"""
import argparse, json, math, shutil, zipfile
from collections import Counter
from pathlib import Path
import numpy as np
from collect import JOINTS, sha, write
from full_match import catalog, source_stream, finite, xy

SCHEMA="pitchlab-state-sequences/v1"
METHOD="masked-observation-transitions-v1"
SPLIT_VERSION="match-disjoint-v1"
HISTORY_S=.4
TARGET_S=(.2,.4)
CORE_S=60
# Deliberately fixed by actual match (not clip or data type); same match in a
# different format must keep its split. Two pose and two Metrica games cannot
# populate three independent partitions.
SPLITS={
    "SC-1925299":"train","SC-1996435":"test","MET-1":"train","MET-2":"test",
    "SC-1874553":"train","SC-1886347":"train","SC-1899585":"train",
    "SC-1927964":"train","SC-1953632":"train","SC-1959846":"train",
    "SC-1986691":"train","SC-1996436":"train","SC-2006229":"train",
    "SC-2006363":"train","SC-2007448":"train","SC-2007721":"train",
    "SC-2010085":"validation","SC-2011166":"validation","SC-2013725":"validation",
    "SC-2015213":"test","SC-2016236":"test","SC-2017461":"test"
}
FEATURES=("player_listed","player_detected","player_xy","player_xy_mask","ball_xy","ball_xy_mask","ball_z","ball_z_mask",
          "possession_group","holder_reported","holder_slot","holder_slot_mask")
POSE_FEATURES=("joint_xyz","joint_xyz_mask","joint_error_cm","joint_error_mask")
GROUPS={"home team":1,"home":1,"away team":2,"away":2}
F32_MAX=float(np.finfo(np.float32).max)
def match_key(spec):return spec["id"].rsplit("-",1)[0]
def split(spec):
    key=match_key(spec)
    if key not in SPLITS:raise ValueError("unassigned match: "+key)
    return SPLITS[key]
def steps(fps):
    if fps not in (10,25):raise ValueError("unsupported source FPS")
    return round(HISTORY_S*fps),tuple([1]+[round(t*fps) for t in TARGET_S])
def float32(v):
    if not finite(v) or abs(v)>F32_MAX:raise ValueError("invalid finite coordinate")
    return np.float32(v)
def vec(v):
    if any(abs(a)>F32_MAX for a in v):raise ValueError("coordinate exceeds float32")
    return v

class FrameEncoder:
    def __init__(self,roster,slots,kind):
        self.roster=roster;self.slots=slots;self.kind=kind;self.ids={}
    def slot(self,pid):
        if pid not in self.ids:
            if len(self.ids)>=self.slots:raise ValueError("roster capacity mismatch")
            self.ids[pid]=len(self.ids)
        return self.ids[pid]
    def encode(self,row):
        f=int(row["frame"]);p=int(row["period"]);n=self.slots
        a=dict(source_frame=np.int64(f),period=np.uint8(p),player_listed=np.zeros(n,bool),
               player_detected=np.zeros(n,bool),player_xy=np.zeros((n,2),np.float32),player_xy_mask=np.zeros(n,bool),
               ball_xy=np.zeros(2,np.float32),ball_xy_mask=np.bool_(False),ball_z=np.float32(0),ball_z_mask=np.bool_(False),
               possession_group=np.uint8(0),holder_reported=np.bool_(False),holder_slot=np.int16(-1),holder_slot_mask=np.bool_(False))
        if self.kind=="pose":
            a.update(joint_xyz=np.zeros((n,len(JOINTS),3),np.float32),joint_xyz_mask=np.zeros((n,len(JOINTS)),bool),
                     joint_error_cm=np.zeros((n,len(JOINTS)),np.float32),joint_error_mask=np.zeros((n,len(JOINTS)),bool))
        b=row.get("ball_data") or {};bp=xy(b) if b.get("is_detected") else None
        if bp is not None:
            a["ball_xy"]=np.array(vec(bp),dtype=np.float32);a["ball_xy_mask"]=np.bool_(True)
            if finite(b.get("z")) and self.kind=="pose":
                a["ball_z"]=float32(b["z"]);a["ball_z_mask"]=np.bool_(True)
        seen=set()
        for player in row.get("player_data") or []:
            pid=str(player["player_id"])
            if pid in seen:raise ValueError("duplicate player in source frame")
            seen.add(pid);self.roster.setdefault(pid,dict(team="unknown",role="unknown",role_source="not in lineup"))
            k=self.slot(pid);a["player_listed"][k]=True
            if not player.get("is_detected"):continue
            a["player_detected"][k]=True
            point=xy(player)
            if point is not None:a["player_xy"][k]=vec(point);a["player_xy_mask"][k]=True
            if self.kind=="pose":
                j=player.get("joints") or {}
                for i,name in enumerate(JOINTS):
                    q=j.get(name)
                    if not isinstance(q,dict):continue
                    v=q.get("xyz")
                    if not isinstance(v,list) or len(v)!=3 or not all(finite(x) for x in v):continue
                    a["joint_xyz"][k,i]=vec(v);a["joint_xyz_mask"][k,i]=True
                    e=q.get("p90_mae_cm")
                    if finite(e) and e>=0:a["joint_error_cm"][k,i]=float32(e);a["joint_error_mask"][k,i]=True
        pos=row.get("possession") or {};a["possession_group"]=np.uint8(GROUPS.get(pos.get("group"),0))
        if pos.get("player_id") is not None:
            pid=str(pos["player_id"]);a["holder_reported"]=np.bool_(True)
            if pid in self.roster:
                a["holder_slot"]=np.int16(self.slot(pid));a["holder_slot_mask"]=np.bool_(True)
        return a
    def anonymous_slots(self):
        # Preserve actual first-use slot order, align with corpus's sorted-ID Pxxx mapping.
        anon={pid:f"P{i+1:03}" for i,pid in enumerate(sorted(self.roster))}
        for pid in sorted(self.roster):self.slot(pid)
        if len(self.ids)!=self.slots:raise ValueError("roster slot count mismatch")
        by_slot=sorted(self.ids,key=self.ids.get)
        return [dict(player_id=anon[pid],**self.roster[pid]) for pid in by_slot]

def stack_rows(rows):return {key:np.stack([row[key] for row in rows]) for key in rows[0]}
def write_npz(path,arrays):
    # np.savez_compressed uses fixed ZIP entry timestamps; no pickle or object arrays.
    np.savez_compressed(path,**arrays)
def shard_specs(rows,h,targets,core_size):
    """Yield lists containing core and sufficient contiguous context.
    core frames appear exactly once, even for segments with no eligible anchors.
    """
    buf=[];offset=0;prev=None;future=targets[-1]
    def emit(end):
        a=np.arange(max(offset,h),min(end,len(buf)-future),dtype=np.int32)
        return list(buf),offset,end,a
    for item in rows:
        now=(int(item["period"]),int(item["source_frame"]))
        if prev is not None and (now[0]!=prev[0] or now[1]!=prev[1]+1):
            if len(buf)>offset:yield emit(len(buf))
            buf=[];offset=0
        buf.append(item);prev=now
        if len(buf)>=offset+core_size+future:
            end=offset+core_size
            yield emit(end)
            keep=max(0,end-h);buf=buf[keep:];offset=end-keep
    if len(buf)>offset:yield emit(len(buf))

def validate_shard(a,kind,fps,slots):
    h,targets=steps(fps);f=a["source_frame"];p=a["period"];n=len(f)
    expected=set(FEATURES)|{"source_frame","period","core","anchor_index","target_offsets"}
    if kind=="pose":expected|=set(POSE_FEATURES)
    if set(a)!=expected or n==0 or not np.all(np.diff(f)==1) or not np.all(p==p[0]) or p[0] not in (1,2):raise ValueError("invalid shard fields or time continuity")
    if f.dtype!=np.int64 or p.dtype!=np.uint8:raise ValueError("invalid frame dtype")
    c=a["core"];lo,hi=map(int,c)
    if c.shape!=(2,) or not 0<=lo<hi<=n or a["target_offsets"].tolist()!=list(targets):raise ValueError("invalid core/horizons")
    if not np.array_equal(a["anchor_index"],np.arange(max(lo,h),min(hi,n-targets[-1]),dtype=np.int32)):raise ValueError("invalid anchors or future leakage")
    shapes={"player_listed":(n,slots),"player_detected":(n,slots),"player_xy":(n,slots,2),"player_xy_mask":(n,slots),
            "ball_xy":(n,2),"ball_xy_mask":(n,),"ball_z":(n,),"ball_z_mask":(n,),
            "possession_group":(n,),"holder_reported":(n,),"holder_slot":(n,),"holder_slot_mask":(n,)}
    if kind=="pose":shapes.update(joint_xyz=(n,slots,len(JOINTS),3),joint_xyz_mask=(n,slots,len(JOINTS)),
                                  joint_error_cm=(n,slots,len(JOINTS)),joint_error_mask=(n,slots,len(JOINTS)))
    for k,shape in shapes.items():
        v=a[k]
        expected_dtype=np.bool_ if k.endswith("_mask") or k in ("player_listed","player_detected","holder_reported") else np.int16 if k=="holder_slot" else np.uint8 if k=="possession_group" else np.float32
        if v.shape!=shape or v.dtype!=expected_dtype or not np.all(np.isfinite(v)):raise ValueError("invalid shape/dtype/value: "+k)
    def masked(key,mask):
        if np.any(a[key][~a[mask]]!=0):raise ValueError("missing value not masked: "+key)
    masked("player_xy","player_xy_mask");masked("ball_xy","ball_xy_mask");masked("ball_z","ball_z_mask")
    if np.any(a["player_detected"] & ~a["player_listed"]) or np.any(a["player_xy_mask"] & ~a["player_detected"]) or np.any(a["ball_z_mask"] & ~a["ball_xy_mask"]):raise ValueError("contradictory observation masks")
    if np.any(a["holder_slot"][~a["holder_slot_mask"]]!=-1) or np.any(a["holder_slot_mask"] & ~a["holder_reported"]) or np.any((a["holder_slot"][a["holder_slot_mask"]]<0)|(a["holder_slot"][a["holder_slot_mask"]]>=slots)) or np.any(a["possession_group"]>2):raise ValueError("invalid possession encoding")
    if kind=="pose":
        masked("joint_xyz","joint_xyz_mask");masked("joint_error_cm","joint_error_mask")
        if np.any(a["joint_xyz_mask"] & ~a["player_detected"][...,None]) or np.any(a["joint_error_mask"] & ~a["joint_xyz_mask"]) or np.any(a["joint_error_cm"]<0):raise ValueError("invalid joint observation mask")
    elif np.any(a["ball_z_mask"]):raise ValueError("horizontal-only source has Z")
    return lo,hi

def sample_at(a,anchor,fps):
    """Causal loader: future observations never appear in history inputs."""
    h,targets=steps(fps);anchor=int(anchor)
    if anchor not in a["anchor_index"]:raise ValueError("anchor not eligible")
    ids=np.array(targets,dtype=np.int32)+anchor
    features=FEATURES+(POSE_FEATURES if "joint_xyz" in a else ())
    return dict(input={k:a[k][anchor-h:anchor+1] for k in features},
                target={k:a[k][ids] for k in features},
                metadata=dict(anchor_frame=int(a["source_frame"][anchor]),period=int(a["period"][anchor]),
                              target_frames=a["source_frame"][ids].tolist(),fps=fps))
def iter_samples(dataset,split_name=None):
    """Yield source, split, sample; use masks in losses and never learn targets from missing values."""
    manifest=json.loads((dataset/"manifest.json").read_text())
    if split_name is not None and manifest["split"]!=split_name:return
    for sh in manifest["shards"]:
        path=dataset/sh["path"]
        if sha(path)!=sh["sha256"]:raise ValueError("shard hash mismatch")
        with np.load(path,allow_pickle=False) as a:
            # Materialize per shard once, not once per sample.
            a={k:a[k] for k in a.files}
            validate_shard(a,manifest["kind"],manifest["fps"],len(manifest["slots"]))
            for anchor in a["anchor_index"]:yield manifest["source_id"],manifest["split"],sample_at(a,anchor,manifest["fps"])

def convert(rows,roster,kind,fps,slots,dest,core_s=CORE_S):
    h,targets=steps(fps);encoder=FrameEncoder(roster,slots,kind);counts=Counter();other=Counter();periods=Counter();last={};prev=None
    def encoded():
        nonlocal prev
        for raw in rows:
            counts["source_rows"]+=1
            rp=raw.get("period")
            if rp not in (1,2,"1","2"):
                other[str(rp) if rp is not None else "unknown"]+=1;continue
            p,f=int(rp),int(raw["frame"])
            if p in last and f<=last[p]:raise ValueError("duplicate or nonmonotonic period frame")
            if prev is None or p!=prev[0] or f!=prev[1]+1:counts["contiguous_runs"]+=1
            last[p]=f;prev=(p,f);periods[str(p)]+=1
            b=raw.get("ball_data") or {}
            if b.get("is_detected") and xy(b) is not None and finite(b.get("z")):counts["source_ball_z_numeric_samples"]+=1
            yield encoder.encode(raw)
    dest.mkdir(parents=True,exist_ok=True);shards=[]
    for buf,lo,hi,anchors in shard_specs(encoded(),h,targets,max(1,round(core_s*fps))):
        a=stack_rows(buf);a.update(core=np.array([lo,hi],np.int32),anchor_index=anchors,target_offsets=np.array(targets,np.int32))
        validate_shard(a,kind,fps,slots)
        # Count only owned core frames; overlap is never a second sample.
        core=slice(lo,hi);nf=hi-lo;counts["core_frames"]+=nf;counts["eligible_anchors"]+=len(anchors)
        counts["player_listed_frames"]+=int(a["player_listed"][core].sum());counts["player_observed_xy_frames"]+=int(a["player_xy_mask"][core].sum())
        counts["ball_observed_xy_frames"]+=int(a["ball_xy_mask"][core].sum());counts["ball_observed_xyz_frames"]+=int(a["ball_z_mask"][core].sum())
        if kind=="pose":counts["joint_xyz_samples"]+=int(a["joint_xyz_mask"][core].sum());counts["joint_error_samples"]+=int(a["joint_error_mask"][core].sum())
        # Anchors with any observed future XY/joint/ball target. Empty-target
        # anchors kept in the index, excluded from loss rather than invented.
        ia=anchors[:,None]+np.array(targets,dtype=np.int32)[None,:]
        valid=a["player_xy_mask"][ia].any(axis=(1,2))|a["ball_xy_mask"][ia].any(axis=1)
        if kind=="pose":valid|=a["joint_xyz_mask"][ia].any(axis=(1,2,3))
        counts["anchors_with_observed_target"]+=int(valid.sum())
        name=f"shard-{len(shards):04}.npz";path=dest/name;write_npz(path,a)
        # Read back actual serialized arrays; check file bytes, shape, masks and split boundaries.
        with np.load(path,allow_pickle=False) as loaded:
            loaded_data={k:loaded[k] for k in loaded.files}
            validate_shard(loaded_data,kind,fps,slots)
            for k,v in a.items():
                if not np.array_equal(v,loaded_data[k]):raise ValueError("NPZ readback mismatch "+k)
        shards.append(dict(path=name,sha256=sha(path),bytes=path.stat().st_size,period=int(a["period"][lo]),
                           first_core_frame=int(a["source_frame"][lo]),last_core_frame=int(a["source_frame"][hi-1]),
                           core_frames=nf,anchors=len(anchors),stored_frames=len(buf)))
    if counts["core_frames"]!=sum(periods.values()) or not counts["core_frames"]:raise ValueError("frame accounting mismatch")
    slot_info=encoder.anonymous_slots()
    # Compute GK coverage using final stable anonymous slot mapping.
    g=[i for i,r in enumerate(slot_info) if r["role"]=="gk"]
    for s in shards:
        with np.load(dest/s["path"],allow_pickle=False) as a:
            lo,hi=map(int,a["core"]);counts["gk_observed_xy_frames"]+=int(a["player_xy_mask"][lo:hi,g].sum())
            if kind=="pose":counts["gk_joint_xyz_samples"]+=int(a["joint_xyz_mask"][lo:hi,g].sum())
    totals={k:counts[k] for k in ("source_rows","core_frames","eligible_anchors","anchors_with_observed_target",
             "player_listed_frames","player_observed_xy_frames","ball_observed_xy_frames","ball_observed_xyz_frames","source_ball_z_numeric_samples","joint_xyz_samples",
             "joint_error_samples","gk_observed_xy_frames","gk_joint_xyz_samples","contiguous_runs")}
    totals.update(other_period_rows=dict(other),period_frames=dict(periods),excluded_boundary_anchors=counts["core_frames"]-counts["eligible_anchors"],
                  empty_target_anchors=counts["eligible_anchors"]-counts["anchors_with_observed_target"],
                  shards=len(shards),dataset_bytes=sum(s["bytes"] for s in shards))
    return totals,slot_info,shards

def read_corpus(root):
    v=json.loads((root/"index.json").read_text())
    if v["schema"]!="pitchlab-match-corpus/v1":raise ValueError("unexpected corpus schema")
    return {e["source_id"]:e for e in v["entries"]}
def process(spec,entry,corpus,cache,dest):
    sid=spec["id"];mp=corpus/"sources"/sid/"manifest.json"
    if entry["manifest"]!=f"sources/{sid}/manifest.json" or sha(mp)!=entry["manifest_sha256"]:raise ValueError("corpus manifest SHA mismatch")
    m=json.loads(mp.read_text())
    if m["source_id"]!=sid or m["kind"]!=spec["kind"] or m["fps"]!=spec["fps"]:raise ValueError("source identity mismatch")
    rows,bounds,roster,prov,notes=source_stream(spec,cache)
    if prov!=m["source_files"]:raise ValueError("source files differ from verified corpus")
    summary,slots,shards=convert(rows,roster,spec["kind"],spec["fps"],len(m["roster"]),dest)
    adr={r["player_id"]:{k:v for k,v in r.items() if k!="player_id"} for r in slots}
    if adr!=m["roster"]:raise ValueError("source roster mismatch")
    for k,v in (("source_rows","source_rows"),("core_frames","period_frames"),("player_observed_xy_frames","player_observed_xy_frames"),
                ("ball_observed_xy_frames","ball_observed_xy_frames"),("source_ball_z_numeric_samples","ball_observed_xyz_frames"),
                ("joint_xyz_samples","joint_xyz_samples"),("gk_observed_xy_frames","gk_observed_xy_frames"),("gk_joint_xyz_samples","gk_joint_xyz_samples"),
                ("other_period_rows","other_period_rows")):
        if summary[k]!=m["summary"][v]:raise ValueError("coverage mismatch: "+k)
    if summary["period_frames"]!={str(p["period"]):p["observed_frames"] for p in m["summary"]["periods"]}:raise ValueError("period coverage mismatch")
    h,targets=steps(spec["fps"])
    write(dest/"manifest.json",dict(schema=SCHEMA,method=METHOD,split_version=SPLIT_VERSION,source_id=sid,match_key=match_key(spec),
         split=split(spec),kind=spec["kind"],fps=spec["fps"],corpus_manifest_sha256=entry["manifest_sha256"],source_files=prov,
         slots=slots,joint_order=JOINTS if spec["kind"]=="pose" else [],source_periods=m["summary"]["periods"],
         history_steps=h,target_offsets=list(targets),core_seconds=CORE_S,summary=summary,shards=shards,
         units={"player_xy":"m, provider pitch XY","ball_xy":"m, provider pitch XY","ball_z":"m, provider pitch Z only pose source",
                "joint_xyz":"m, provider XY and relative body Z; not a common absolute Z with ball",
                "joint_error_cm":"provider p90 MAE in cm, not confidence bound","time":"source_frame / fps; within period"},
         features=list(FEATURES+(POSE_FEATURES if spec["kind"]=="pose" else ())),
         possession_group_codes={"0":"unknown/other","1":"home","2":"away"},
         limitations=["float32 training representation, pinned original remains precision authority",
         "zero only as a masked storage sentinel, never impute; holder -1 if unknown",
         "player_listed/detected are provider flags, absence does not establish substitution or off-field",
         "no semantic move classes, motor commands, contact forces, intentions, inferred body height or causal controls",
         "match-disjoint only, not player-disjoint; pose & Metrica have no independent validation match",
         "horizontal tracking Z numbers are not validated as height; only their numeric source count is reported; Z target masked",
         "native FPS, no upsampling; variable slots per source; future target samples separated from history",
         "observational transitions, not reinforcement-learning actions"]))
    print(f"{sid} {split(spec)}: {summary['core_frames']} source frames, {summary['eligible_anchors']} anchors, {summary['shards']} verified shards")

def choose(kind,cache,corpus,existing,stage,progress,requested=None):
    cache.mkdir(parents=True,exist_ok=True);stage.mkdir(parents=True,exist_ok=True);entries=read_corpus(corpus)
    errors=[];success=None
    specs=[s for s in catalog() if s["kind"]==kind and s["id"] in entries and (s["id"]==requested if requested else not (existing/"sources"/s["id"]/"manifest.json").is_file())]
    if requested and not specs:raise ValueError("requested source is not in this lane/corpus")
    for spec in specs[:3]:
        sid=spec["id"];p=stage/sid
        try:
            process(spec,entries[sid],corpus,cache,p);success=sid;break
        except (ValueError,KeyError,TypeError,OSError,zipfile.BadZipFile) as e:
            shutil.rmtree(p,ignore_errors=True);errors.append(dict(source_id=sid,error=str(e)[:400]));print(f"::warning::{sid}: {e}")
            if requested:raise
    write(progress,dict(kind=kind,source_id=success,progress=success is not None,errors=errors))

def build_index(root,corpus):
    entries=[];src=read_corpus(corpus);plan={s["id"]:{"match_key":match_key(s),"kind":s["kind"],"fps":s["fps"],"split":split(s)} for s in catalog()}
    for d in sorted((root/"sources").glob("*")):
        p=d/"manifest.json"
        if not p.exists():continue
        m=json.loads(p.read_text());sid=d.name
        if m["schema"]!=SCHEMA or m["method"]!=METHOD or m["split_version"]!=SPLIT_VERSION or m["source_id"]!=sid or sid not in src or m["corpus_manifest_sha256"]!=src[sid]["manifest_sha256"] or any(m[k]!=plan[sid][k] for k in ("match_key","kind","fps","split")):raise ValueError("manifest identity/split mismatch")
        if sum(s["core_frames"] for s in m["shards"])!=m["summary"]["core_frames"] or sum(s["anchors"] for s in m["shards"])!=m["summary"]["eligible_anchors"]:raise ValueError("manifest shard counts mismatch")
        receipts=[]
        for rp in sorted((d/"receipts").glob("*.json")):
            r=json.loads(rp.read_text())
            if r["source_id"]!=sid or r["manifest_sha256"]!=sha(p) or not isinstance(r["artifact_id"],str) or not r["artifact_id"].isdigit():raise ValueError("artifact receipt mismatch")
            receipts.append(r)
        if not receipts:raise ValueError("dataset not archived yet")
        receipt=max(receipts,key=lambda r:(int(r["run_id"]),int(r["run_attempt"])))
        entries.append(dict(source_id=sid,**plan[sid],manifest=f"sources/{sid}/manifest.json",manifest_sha256=sha(p),
                            corpus_manifest_sha256=m["corpus_manifest_sha256"],summary=m["summary"],artifact=receipt))
    write(root/"index.json",dict(schema=SCHEMA,method=METHOD,split_version=SPLIT_VERSION,source_plan=plan,entries=entries,
         note="Git stores immutable manifests/receipts. NPZs are expiring Actions artifacts; regenerate from pinned source with learning_dataset.py."))

def receipt(path,manifest,source_id,run_id,run_attempt,artifact_id,artifact_digest,artifact_url):
    if not all(str(x).isdigit() for x in (run_id,run_attempt,artifact_id)):raise ValueError("invalid archive receipt")
    write(path,dict(source_id=source_id,manifest_sha256=sha(manifest),run_id=run_id,run_attempt=run_attempt,
                    artifact_id=artifact_id,artifact_digest=artifact_digest,artifact_url=artifact_url,retention_days=7))
if __name__=="__main__":
    p=argparse.ArgumentParser();sub=p.add_subparsers(dest="cmd",required=True)
    c=sub.add_parser("collect");c.add_argument("--kind",choices=["tracking","pose","metrica"],required=True)
    for k in ("cache","corpus","existing","stage","progress"):c.add_argument("--"+k,type=Path,required=True)
    c.add_argument("--source-id")
    i=sub.add_parser("index");i.add_argument("--root",type=Path,required=True);i.add_argument("--corpus",type=Path,required=True)
    r=sub.add_parser("receipt");r.add_argument("--path",type=Path,required=True);r.add_argument("--manifest",type=Path,required=True)
    for k in ("source-id","run-id","run-attempt","artifact-id","artifact-digest","artifact-url"):r.add_argument("--"+k,required=True)
    a=p.parse_args()
    if a.cmd=="collect":choose(a.kind,a.cache,a.corpus,a.existing,a.stage,a.progress,a.source_id)
    elif a.cmd=="index":build_index(a.root,a.corpus)
    else:receipt(a.path,a.manifest,a.source_id,a.run_id,a.run_attempt,a.artifact_id,a.artifact_digest,a.artifact_url)
