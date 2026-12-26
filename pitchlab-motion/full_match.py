"""Neutral, whole-match source inventory and streaming specialist analyses.

The immutable provider files remain the coordinate-level source of truth. We
index every period frame, including empty/missing windows, and publish generic
derived measurements. No action labels participate in selection.
"""
import argparse, csv, gzip, io, json, math, time, zipfile
from collections import Counter, defaultdict
from pathlib import Path
from collect import GH, HF, TRACK_COMMIT, POSE_COMMIT, MATCHES, JOINTS, download, sha, write, pose
from collect_tracking import SOURCES
from collect_gk import MET_BLOBS, MET_KEEPER, met_file, met_xy, checked_download

SCHEMA='pitchlab-match-corpus/v1'
WINDOW_SECONDS=10
CONTEXTS=('holder','same_team_nonholder','team_in_possession_unknown_holder','opponent_out_of_possession','unknown')
def catalog():
    result=[]
    for m,h in MATCHES.items():
        result.append(dict(id=f'SC-{m}-pose',match=m,kind='pose',fps=25,url=f'{HF}/resolve/{POSE_COMMIT}/raw/{m}.jsonl.zip',sha256=h,credit='SkillCorner / PySport',license='MIT'))
    for m,h in SOURCES.items():
        name=f'{m}_tracking_extrapolated.jsonl'
        result.append(dict(id=f'SC-{m}-tracking',match=m,kind='tracking',fps=10,url=f'https://media.githubusercontent.com/media/SkillCorner/opendata/{TRACK_COMMIT}/data/matches/{m}/{name}',sha256=h,credit='SkillCorner / PySport',license='MIT'))
    for m in MET_BLOBS:
        result.append(dict(id=f'MET-{m}-tracking',match=str(m),kind='metrica',fps=25,credit='Metrica Sports',license='Metrica public sample attribution'))
    return result
def finite(x):return type(x) in (int,float) and math.isfinite(x)
def xy(p):
    v=[p.get('x'),p.get('y')]
    return v if all(finite(x) for x in v) else None
def distance(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])
def context(pid,team,possession,roster):
    holder=possession.get('player_id')
    group={'home team':'home','away team':'away','home':'home','away':'away'}.get(possession.get('group'))
    if holder is not None:
        holder=str(holder)
        if holder==pid:return 'holder'
        holder_team=roster.get(holder,{}).get('team')
        if holder_team in ('home','away'):
            if group and group!=holder_team:return 'unknown'
            group=holder_team
    if group not in ('home','away') or team not in ('home','away'):return 'unknown'
    if team!=group:return 'opponent_out_of_possession'
    return 'same_team_nonholder' if holder is not None and holder in roster else 'team_in_possession_unknown_holder'
def sc_roster(meta):
    home,away=meta.get('home_team',{}).get('id'),meta.get('away_team',{}).get('id')
    result={}
    for p in meta.get('players',[]):
        pid=str(p['id']);role=p.get('player_role') or {};team='home' if p.get('team_id')==home else 'away' if p.get('team_id')==away else 'unknown'
        result[pid]=dict(team=team,role='gk' if role.get('acronym')=='GK' or role.get('position_group')=='Goalkeeper' else 'field' if role.get('acronym') else 'unknown',role_source='provider lineup')
    return result
def player_stats():
    return dict(source_player_frames=0,observed_xy_frames=0,context_frames={k:0 for k in CONTEXTS},
        context_observed_xy={k:0 for k in CONTEXTS},context_path_m={k:0.0 for k in CONTEXTS},xy_path_m=0.0,xy_velocity_samples=0,max_xy_speed_m_s=0.0,
        joint_xyz_samples=[0]*len(JOINTS),joint_error_samples=[0]*len(JOINTS),joint_error_sum_cm=[0.0]*len(JOINTS))
def add_player(t,pid,ctx,frame,period,point,joints,previous,fps):
    t['source_player_frames']+=1;t['context_frames'][ctx]+=1
    if point is not None:
        t['observed_xy_frames']+=1;t['context_observed_xy'][ctx]+=1
        prev=previous.get(pid)
        if prev and prev[0]==period and prev[1]==frame-1:
            dist=distance(point,prev[2]);t['xy_path_m']+=dist;t['xy_velocity_samples']+=1;t['max_xy_speed_m_s']=max(t['max_xy_speed_m_s'],dist*fps)
            if prev[3]==ctx:t['context_path_m'][ctx]+=dist
        previous[pid]=(period,frame,point,ctx)
    else:previous.pop(pid,None)
    if isinstance(joints,dict):
        for i,k in enumerate(JOINTS):
            j=joints.get(k)
            if not isinstance(j,dict):continue
            v=j.get('xyz')
            if isinstance(v,list) and len(v)==3 and all(finite(x) for x in v):
                t['joint_xyz_samples'][i]+=1
                err=j.get('p90_mae_cm')
                if finite(err) and err>=0:t['joint_error_samples'][i]+=1;t['joint_error_sum_cm'][i]+=err
def blank_window(period,start,end):
    return dict(period=period,start_frame=start,end_frame=end,source_frames=0,source_outside_expected=0,ball_xy_frames=0,ball_xyz_frames=0,
        ball_xy_path_m=0.0,ball_xy_velocity_samples=0,max_ball_xy_speed_m_s=0.0,possession_frames={k:0 for k in ('known_holder','known_team_only','unknown')},players={})
def compact(v):
    if isinstance(v,float):return round(v,6)
    if isinstance(v,list):return [compact(x) for x in v]
    if isinstance(v,dict):return {k:compact(x) for k,x in v.items()}
    return v
def source_stream(spec,cache):
    """Return normalized rows, source bounds, role/teams, raw source provenance."""
    if spec['kind']=='metrica':
        game=int(spec['match'])
        files={t:met_file(cache,game,f'RawTrackingData_{t}_Team.csv') for t in ('Home','Away')}
        roster={}
        def teamrows(path,team):
            with path.open(encoding='utf-8-sig',newline='') as f:
                r=csv.reader(f);next(r);next(r);head=next(r)
                pairs=[(i,k) for i,k in enumerate(head) if k.startswith('Player')];ball=head.index('Ball')
                for _,k in pairs:roster[k]=dict(team=team.lower(),role='gk' if k==MET_KEEPER[team] else 'field',role_source='sample goalkeeper mapping (prior save annotation)')
                for row in r:
                    if not row:continue
                    frame,period=int(row[1]),int(row[0]);ps=[]
                    for i,k in pairs:
                        v=met_xy(row[i],row[i+1])
                        # Metrica's NaNs include players not on field. Keep missing
                        # slots in the roster but never count them as observed.
                        if v is not None:ps.append(dict(player_id=k,x=v[0],y=v[1],is_detected=True))
                    yield frame,period,met_xy(row[ball],row[ball+1]),ps
        def rows():
            import itertools
            for a,b in itertools.zip_longest(teamrows(files['Home'][0],'Home'),teamrows(files['Away'][0],'Away')):
                if a is None or b is None or a[:2]!=b[:2]:raise ValueError('Metrica team frame mismatch')
                v=a[2] if a[2] is not None else b[2]
                if a[2] is not None and b[2] is not None and distance(a[2],b[2])>1e-5:v=None
                yield dict(frame=a[0],period=a[1],player_data=a[3]+b[3],ball_data=dict(x=v[0],y=v[1],is_detected=True) if v else {},possession={})
        prov=[dict(url=u,sha256=sha(p),git_blob=MET_BLOBS[game][f'RawTrackingData_{t}_Team.csv']) for t,(p,u) in files.items()]
        return rows(),{},roster,prov,'source first/last frame per period; no independent period bounds or possession labels'
    m=spec['match'];name=f'{m}_match.json';meta_path=cache/name
    meta_url=f'{GH}/{TRACK_COMMIT}/data/matches/{m}/{name}';download(meta_url,meta_path)
    meta=json.loads(meta_path.read_text())
    conv=pose if spec['kind']=='pose' else int
    bounds={int(p['period']):(conv(p['start_frame']),conv(p['end_frame'])) for p in meta['match_periods'] if p.get('period') in (1,2,'1','2') and p.get('start_frame') is not None and p.get('end_frame') is not None}
    raw=cache/(f'{m}.zip' if spec['kind']=='pose' else f'{m}_tracking_extrapolated.jsonl')
    checked_download(spec['url'],raw,spec['sha256'])
    def rows():
        if spec['kind']=='pose':
            with zipfile.ZipFile(raw) as z,z.open(f'{m}.jsonl') as f:
                for line in f:yield json.loads(line)
        else:
            with raw.open('rb') as f:
                for line in f:yield json.loads(line)
    return rows(),bounds,sc_roster(meta),[dict(url=spec['url'],sha256=spec['sha256']),dict(url=meta_url,sha256=sha(meta_path))],'provider match period bounds (pose converted from 10Hz); detected points only'
def scan(rows,bounds,roster,fps,kind,path):
    width=fps*WINDOW_SECONDS
    previous={};ballprev=None;last_by_period={};range_seen={};seen_count=Counter();inside=Counter();outside=Counter();other=Counter();windows={}
    totals={k:0 for k in CONTEXTS};context_observed={k:0 for k in CONTEXTS};gk_context={k:0 for k in CONTEXTS}
    summary=dict(source_rows=0,period_frames=0,player_observed_xy_frames=0,joint_xyz_samples=0,ball_observed_xy_frames=0,ball_observed_xyz_frames=0,gk_observed_xy_frames=0,gk_joint_xyz_samples=0,gk_source_player_frames=0)
    origins={p:a for p,(a,b) in bounds.items()}
    def get_window(period,f):
        anchor=origins.setdefault(period,f);a=anchor+((f-anchor)//width)*width;b=a+width-1
        return windows.setdefault((period,a),blank_window(period,a,b))
    # All available frames in both periods, including non-possession and dead-ball.
    for row in rows:
        summary['source_rows']+=1
        raw_period=row.get('period')
        if raw_period not in (1,2,'1','2'):
            other[str(raw_period) if raw_period is not None else 'unknown']+=1;continue
        p=int(raw_period);f=int(row['frame'])
        if p in last_by_period and f<=last_by_period[p]:raise ValueError('duplicate or nonmonotonic match frame')
        last_by_period[p]=f;seen_count[p]+=1;summary['period_frames']+=1
        range_seen.setdefault(p,[f,f])[1]=f
        w=get_window(p,f);w['source_frames']+=1
        if p in bounds:
            if bounds[p][0]<=f<=bounds[p][1]:inside[p]+=1
            else:outside[p]+=1;w['source_outside_expected']+=1
        pos=row.get('possession') or {}
        key='known_holder' if pos.get('player_id') is not None else 'known_team_only' if pos.get('group') in ('home team','away team','home','away') else 'unknown'
        w['possession_frames'][key]+=1
        b=row.get('ball_data') or {};bp=xy(b) if b.get('is_detected') else None
        if bp is not None:
            w['ball_xy_frames']+=1;summary['ball_observed_xy_frames']+=1
            if finite(b.get('z')):w['ball_xyz_frames']+=1;summary['ball_observed_xyz_frames']+=1
            if ballprev and ballprev[0]==p and ballprev[1]==f-1:
                d=distance(bp,ballprev[2]);w['ball_xy_path_m']+=d;w['ball_xy_velocity_samples']+=1;w['max_ball_xy_speed_m_s']=max(w['max_ball_xy_speed_m_s'],d*fps)
            ballprev=(p,f,bp)
        else:ballprev=None
        frame_ids=set()
        for player in row.get('player_data') or []:
            pid=str(player['player_id'])
            if pid in frame_ids:raise ValueError('duplicate player in source frame')
            frame_ids.add(pid)
            info=roster.setdefault(pid,dict(team='unknown',role='unknown',role_source='not in lineup'))
            ctx=context(pid,info['team'],pos,roster);totals[ctx]+=1
            point=xy(player) if player.get('is_detected') else None;joints=player.get('joints') if player.get('is_detected') and kind=='pose' else None
            t=w['players'].setdefault(pid,player_stats()) if pid not in w['players'] else w['players'][pid]
            before=sum(t['joint_xyz_samples']) if joints else 0
            add_player(t,pid,ctx,f,p,point,joints,previous,fps)
            n=sum(t['joint_xyz_samples'])-before if joints else 0
            summary['joint_xyz_samples']+=n
            if point is not None:summary['player_observed_xy_frames']+=1;context_observed[ctx]+=1
            if info['role']=='gk':
                summary['gk_source_player_frames']+=1;gk_context[ctx]+=1
                summary['gk_joint_xyz_samples']+=n
                if point is not None:summary['gk_observed_xy_frames']+=1
    if not summary['period_frames']:raise ValueError('no eligible period frames')
    # Include entirely absent windows so their absence cannot be hidden.
    period_meta=[]
    for p in sorted(set(bounds)|set(range_seen)):
        exp=bounds.get(p);obs=range_seen.get(p);span=exp or tuple(obs)
        a,b=span;anchor=origins.setdefault(p,a)
        for f in range(anchor+((a-anchor)//width)*width,b+1,width):get_window(p,f)
        n=inside[p] if exp else seen_count[p]
        period_meta.append(dict(period=p,expected_bounds=list(span),bounds_source='provider_metadata' if exp else 'observed_span_only',observed_bounds=obs,expected_frames=b-a+1,observed_frames=seen_count[p],missing_inside_expected=b-a+1-n,source_outside_expected=outside[p]))
    path.parent.mkdir(parents=True,exist_ok=True)
    anon={pid:'P'+str(i+1).zfill(3) for i,pid in enumerate(sorted(roster))}
    with path.open('wb') as raw,gzip.GzipFile(fileobj=raw,mode='wb',mtime=0) as gz,io.TextIOWrapper(gz,encoding='utf-8') as out:
        for (p,a),w in sorted(windows.items()):
            b=w['end_frame'];span=bounds.get(p) or range_seen[p]
            w['expected_frames']=max(0,min(b,span[1])-max(a,span[0])+1)
            w['missing_inside_expected']=w['expected_frames']-(w['source_frames']-w['source_outside_expected'])
            w['players']={anon[pid]:t for pid,t in sorted(w['players'].items())}
            out.write(json.dumps(compact(w),ensure_ascii=False,separators=(',',':'),allow_nan=False)+'\n')
    summary.update(windows=len(windows),other_period_rows=dict(other),periods=period_meta,context_player_frames=totals,context_observed_xy_frames=context_observed,gk_context_player_frames=gk_context)
    # Keep only anonymous IDs and roles; names/birthdays never copied.
    return summary,{anon[k]:roster[k] for k in sorted(roster)}
def process(spec,cache,dest):
    rows,bounds,roster,prov,notes=source_stream(spec,cache)
    dest.mkdir(parents=True,exist_ok=True)
    wp=dest/'windows.jsonl.gz'
    summary,anonymous=scan(rows,bounds,roster,spec['fps'],spec['kind'],wp)
    write(dest/'manifest.json',dict(schema=SCHEMA,source_id=spec['id'],match=spec['match'],kind=spec['kind'],fps=spec['fps'],credit=spec['credit'],license=spec['license'],source_files=prov,
        window_seconds=WINDOW_SECONDS,windows_sha256=sha(wp),windows_file='windows.jsonl.gz',summary=summary,roster=anonymous,joint_order=JOINTS if spec['kind']=='pose' else [],notes=notes,selection='all source period frames; fixed time windows; no event or action selection',raw_policy='full immutable external source remains the frame-coordinate authority; the repository stores coverage and generic derived window measures, not a duplicate of the raw archive'))
    print(f"{spec['id']}: processed {summary['period_frames']} source period frames, {summary['windows']} windows, {summary['gk_observed_xy_frames']} observed GK player-frames")
def build_index(root):
    rows=[]
    for folder in sorted((root/'sources').glob('*')):
        p=folder/'manifest.json'
        if not p.is_file():continue
        m=json.loads(p.read_text());wp=folder/'windows.jsonl.gz'
        if m['schema']!=SCHEMA or m['source_id']!=folder.name or sha(wp)!=m['windows_sha256']:raise ValueError('corpus manifest/hash mismatch')
        rows.append(dict(source_id=m['source_id'],match=m['match'],kind=m['kind'],fps=m['fps'],manifest=f'sources/{folder.name}/manifest.json',manifest_sha256=sha(p),windows=f'sources/{folder.name}/windows.jsonl.gz',windows_sha256=m['windows_sha256'],summary=m['summary']))
    write(root/'index.json',dict(schema=SCHEMA,source_catalog=catalog(),entries=rows,window_seconds=WINDOW_SECONDS))
def collect(kind,cache,existing,stage,progress):
    cache.mkdir(parents=True,exist_ok=True);stage.mkdir(parents=True,exist_ok=True)
    done={p.name for p in (existing/'sources').glob('*') if (p/'manifest.json').is_file()}
    errors=[];success=None
    # A broken source does not block the rest. One whole source checkpoint per run.
    for spec in [s for s in catalog() if s['kind']==kind and s['id'] not in done][:3]:
        try:
            process(spec,cache,stage/'sources'/spec['id']);success=spec['id'];break
        except (OSError,ValueError,KeyError,IndexError,TypeError,zipfile.BadZipFile) as e:
            import shutil
            shutil.rmtree(stage/'sources'/spec['id'],ignore_errors=True)
            errors.append(dict(source_id=spec['id'],error=str(e)[:400]));print(f"::warning::{spec['id']}: {e}")
    write(progress,dict(kind=kind,source_id=success,progress=bool(success),errors=errors))
if __name__=='__main__':
    p=argparse.ArgumentParser();subs=p.add_subparsers(dest='cmd',required=True)
    c=subs.add_parser('collect');c.add_argument('--kind',choices=['pose','tracking','metrica'],required=True)
    for name in ('cache','existing','stage','progress'):c.add_argument('--'+name,type=Path,required=True)
    b=subs.add_parser('index');b.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    if a.cmd=='collect':collect(a.kind,a.cache,a.existing,a.stage,a.progress)
    else:build_index(a.root)
