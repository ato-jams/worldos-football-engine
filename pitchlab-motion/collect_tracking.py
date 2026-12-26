"""Collect detected 10 Hz tracking-only windows from other public SkillCorner matches."""
import argparse,csv,io,json,math,re
from collections import defaultdict,Counter
from pathlib import Path
from collect import GH,TRACK_COMMIT,SCHEMA,table,download,sha,publish
ROOT=Path(__file__).parent
SOURCES=json.loads((ROOT/'tracking-sources.json').read_text())
FPS=10
def candidate_windows(match,phases,events,done):
    by_phase=defaultdict(list)
    for e in events:
        if e['event_type'] in ('player_possession','off_ball_run','defensive_engagement','on_ball_engagement') and e['player_id'].isdigit():by_phase[e['phase_index']].append(e)
    for p in sorted(phases,key=lambda x:int(x['index'])):
        pid=f"SC-{match}-PH{p['index']}"
        if pid in done:continue
        first,last=map(int,(p['frame_start'],p['frame_end']))
        valid=[e for e in by_phase[p['index']] if e['period']==p['period'] and first<=int(e['frame_start'])<=int(e['frame_end'])<=last]
        if not valid:continue
        # Alternate ball possession and other provider-labelled events when available.
        preferred=[e for e in valid if (e['event_type']=='player_possession')==(int(p['index'])%2==0)]
        e=max(preferred or valid,key=lambda r:(min(60,int(r['frame_end'])-int(r['frame_start'])),-int(r['frame_start'])))
        base=int(e['frame_start']);a=max(first,base-10);b=min(last,max(base+10,int(e['frame_end'])+10),base+60)
        if b-a<10:continue
        yield dict(id=pid,phase=p['index'],period=int(p['period']),player=int(e['player_id']),event=e['event_id'],first=a,last=b,base=base,label=e['event_type'],subtype=e['event_subtype'],start=e['start_type'],end=e['end_type'])
def read_tracks(path,selected):
    wanted={f for c in selected for f in range(c['first'],c['last']+1)}
    if not wanted:return {}
    last=max(wanted); rows={}
    with path.open('rb') as file:
        for line in file:
            m=re.match(rb'\s*\{\s*"frame"\s*:\s*(\d+)',line)
            n=int(m[1]) if m else json.loads(line)['frame']
            if n>last:break
            if n in wanted:
                if n in rows:raise ValueError('duplicate source frame')
                rows[n]=json.loads(line)
    return rows
def xy(p):
    x,y=p.get('x'),p.get('y')
    if all(type(v) in (int,float) and math.isfinite(v) for v in (x,y)):return [x,y]
    return None
def render(c, rows, match, provenance):
    frames=[];missing=Counter();out=io.StringIO(newline='');w=csv.writer(out,lineterminator='\n')
    w.writerow(['frame','time_s','ball_x_m','ball_y_m','note'])
    for frame in range(c['first'],c['last']+1):
        row=rows.get(frame)
        if not row or row['period']!=c['period']:return None,'missing frame or period mismatch'
        p=next((p for p in row['player_data'] if p['player_id']==c['player'] and p.get('is_detected')),None)
        point=xy(p) if p else None
        ball_data=row.get('ball_data') or {}; ball=xy(ball_data) if ball_data.get('is_detected') else None
        if point is None:missing['P1']+=1
        if ball is None:missing['ball']+=1
        note=f"P1追跡点XY={point[0]},{point[1]} m（骨盤位置ではない）" if point else "P1追跡点欠測（外挿値は除外）"
        if ball is None:note+=" / 球欠測"
        elapsed=(frame-c['base'])/FPS
        w.writerow([frame,f'{elapsed:.1f}',*(ball or [None,None]),note])
        frames.append([frame,elapsed,ball,{'P1':point} if point else {},row['timestamp']])
    if len(frames)-missing['P1']<math.ceil(.7*len(frames)):return None,'target detected in fewer than 70% of frames'
    pid=c['id'];url=provenance['tracking_url']
    record=dict(kind='series',playId=pid,title=f"SkillCorner {match} PH{c['phase']} {c['label']}・水平追跡",origin='映像推定',source=url,locator=f"試合 {match}、phases_of_play index {c['phase']}、前後半区分 {c['period']}、元イベント {c['event']}、元追跡フレーム {c['first']}–{c['last']}",conditions=f"SkillCorner/PySport MIT。元追跡10 Hz、基準は追跡フレーム {c['base']}（イベント開始、接触確定ではない）。提供元固定ピッチ座標m、中央原点・長辺X/短辺Y、外挿点除外。選手は追跡点で骨盤・関節ではない。JSONに匿名P1のXY、CSVのnoteにも同一値。球高なし。原ファイル SHA-256 {provenance['tracking_sha256']}。",notes=f"元注釈 {c['label']} {c['subtype']}（{c['start']}→{c['end']}）、{len(frames)}標本、欠測: {dict(missing)}。関節・足の面・接地・接触力・高さは得られない。出典・動作判定は要確認。",csv=out.getvalue(),status='未確認',review='')
    return dict(record=record,source=dict(**provenance,match=match,phase=c['phase'],period=c['period'],event=c['event'],frames=[c['first'],c['last']],base=c['base'],missing=dict(missing)),replay=dict(fps=FPS,kind='tracks',frames=frames)),None
def collect(cache,output,limit):
    cache.mkdir(parents=True,exist_ok=True)
    path=output/'index.json'; index=json.loads(path.read_text()) if path.exists() else dict(schema=SCHEMA,batches=[],done=[],rejected=[])
    if index['schema']!=SCHEMA:raise ValueError('wrong index format')
    done=set(index['done'])|{r['id'] for r in index['rejected']};successes=[];rejected=[]
    for match,digest in SOURCES.items():
        refs={}
        for name in ('phases_of_play','dynamic_events'):
            file=f'{match}_{name}.csv';path=cache/file;url=f'{GH}/{TRACK_COMMIT}/data/matches/{match}/{file}'
            download(url,path);refs[name]=(path,url)
        queue=list(candidate_windows(match,table(refs['phases_of_play'][0]),table(refs['dynamic_events'][0]),done))
        if not queue:continue
        file=f'{match}_tracking_extrapolated.jsonl';path=cache/file
        url=f'https://media.githubusercontent.com/media/SkillCorner/opendata/{TRACK_COMMIT}/data/matches/{match}/{file}'
        download(url,path)
        if sha(path)!=digest:raise ValueError(f'{match}: tracking SHA-256 mismatch')
        selected=queue[:4*(limit-len(successes))];rows=read_tracks(path,selected)
        provenance=dict(tracking_url=url,tracking_sha256=digest,tables=[dict(url=u,sha256=sha(p)) for p,u in refs.values()],license='MIT',credit='SkillCorner / PySport')
        for c in selected:
            item,reason=render(c,rows,match,provenance)
            if item:successes.append(item)
            else:rejected.append(dict(id=c['id'],reason=reason))
            if len(successes)==limit:break
        if len(successes)==limit:break
    publish(output,index,successes,rejected)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--cache',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--limit',type=int,default=5);a=p.parse_args()
    if not 1<=a.limit<=20:p.error('limit must be 1..20')
    collect(a.cache,a.output,a.limit)
