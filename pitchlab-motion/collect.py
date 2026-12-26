"""Collect fresh, source-only SkillCorner phase candidates. No private archive inputs."""
import argparse, csv, hashlib, io, json, math, re, shutil, urllib.request, zipfile
from pathlib import Path
from collections import defaultdict, Counter

HF='https://huggingface.co/datasets/SkillCorner/opendata-bodypose'
GH='https://raw.githubusercontent.com/SkillCorner/opendata'
POSE_COMMIT='a62e1ec1e3b82952042a7f7fa9dafd77c0e0822a'
TRACK_COMMIT='4340d274572876239c154c90bc507a9b3250a656'
MATCHES={'1925299':'0415665098d594fb5681815000f7a6312037788a3237910a9f41bb8de5c336a0',
         '1996435':'64bcab2be9776172d062521d9a97e0e6f391fc9cacb331f9e42a6fe88cf8434b'}
FPS=25
JOINTS='nose neck lEye rEye lEar rEar lShoulder rShoulder lElbow rElbow lWrist rWrist lThumb rThumb lPinky rPinky midHip lHip rHip lKnee rKnee lAnkle rAnkle lHeel rHeel lBigToe rBigToe lSmallToe rSmallToe'.split()
POINTS={'midHip':'pelvis','lAnkle':'left_ankle','rAnkle':'right_ankle'}
SCHEMA='pitchlab-motion-batch/v2'
def sha(path):
    with path.open('rb') as f: return hashlib.file_digest(f,'sha256').hexdigest()
def write(path,obj):
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False,separators=(',',':'))+'\n',encoding='utf-8')
    temp.replace(path)
def download(url,path):
    if path.exists(): return
    temp=path.with_suffix('.part')
    req=urllib.request.Request(url,headers={'User-Agent':'PitchLab public motion collection/1.0'})
    with urllib.request.urlopen(req,timeout=120) as src,temp.open('wb') as out: shutil.copyfileobj(src,out,1024**2)
    temp.replace(path)
def table(path):
    with path.open(encoding='utf-8-sig',newline='') as f: return list(csv.DictReader(f))
def pose(frame): return (5*int(frame)+1)//2
def finite_xyz(value):
    if isinstance(value,list) and len(value)==3 and all(type(x) in (float,int) and math.isfinite(x) for x in value):return value
    return None
def candidates(match,phases,events,done):
    by_phase=defaultdict(list)
    for e in events:
        if e['event_type']=='player_possession' and e['player_id'].isdigit():
            by_phase[e['phase_index']].append(e)
    for p in sorted(phases,key=lambda r:int(r['index'])):
        pid=f"SC-{match}-PH{p['index']}"
        if pid in done:continue
        # Select one well-bounded source event per phase. No claim of foot contact.
        first,last=map(int,(p['frame_start'],p['frame_end']))
        valid=[e for e in by_phase[p['index']] if e['period']==p['period'] and first<=int(e['frame_start'])<=int(e['frame_end'])<=last]
        if not valid:continue
        e=max(valid,key=lambda r:(min(60,int(r['frame_end'])-int(r['frame_start'])), -int(r['frame_start'])))
        base=pose(e['frame_start'])
        a=max(pose(first),base-25); b=min(pose(last), max(base+25,pose(e['frame_end'])+25),base+150)
        if b-a<25 or not a<=base<=b:continue
        yield dict(id=pid,phase=p['index'],period=int(p['period']),player=int(e['player_id']),event=e['event_id'],first=a,last=b,base=base,label=p['team_in_possession_phase_type'],start=e['start_type'],end=e['end_type'])
def read_windows(archive, match, selected):
    wanted={i for c in selected for i in range(c['first'],c['last']+1)}
    output={}
    if not wanted:return output
    max_wanted=max(wanted)
    with zipfile.ZipFile(archive) as z, z.open(match+'.jsonl') as f:
        for line in f:
            m=re.match(rb'\s*\{\s*"frame"\s*:\s*(\d+)',line)
            frame=int(m[1]) if m else json.loads(line)['frame']
            if frame>max_wanted:break
            if frame in wanted:
                if frame in output:raise ValueError('duplicate source frame')
                output[frame]=json.loads(line)
    return output
def render(c, rows, match, source_hash, provenance):
    frames=[]; missing=Counter(); csvstream=io.StringIO(newline='')
    writer=csv.writer(csvstream,lineterminator='\n')
    header=['frame','time_s']+[f'{prefix}_{a}_m' for prefix in POINTS.values() for a in 'xy']+['ball_x_m','ball_y_m','ball_z_m','note']
    writer.writerow(header)
    for frame in range(c['first'],c['last']+1):
        row=rows.get(frame)
        if not row or row['period']!=c['period']:return None,'missing frame or period mismatch'
        player=next((p for p in row['player_data'] if p['player_id']==c['player'] and p.get('is_detected')),None)
        joints=(player or {}).get('joints') or {}
        vals=[]; absent=[]
        for name,prefix in POINTS.items():
            point=finite_xyz((joints.get(name) or {}).get('xyz'))
            if point is None: absent.append(prefix)
            vals.extend(point[:2] if point else [None]*2)
        ball_data=row.get('ball_data') or {}
        ball=finite_xyz([ball_data.get(a) for a in 'xyz']) if ball_data.get('is_detected') else None
        if ball is None:absent.append('ball')
        missing.update(absent)
        vals.extend(ball or [None]*3)
        writer.writerow([frame,f"{(frame-c['base'])/FPS:.2f}",*vals,('欠測: '+','.join(absent)) if absent else ''])
        replay=[]
        for key in JOINTS:
            j=joints.get(key) or {}; xyz=finite_xyz(j.get('xyz')); err=j.get('p90_mae_cm')
            replay.append([*xyz,err if type(err) in (int,float) and math.isfinite(err) else None] if xyz else None)
        frames.append([frame,row['timestamp'],ball,{'P1':replay} if any(replay) else {}])
    n=len(frames)
    if n-missing['pelvis']<math.ceil(n*.7):return None,'target pelvis observed in fewer than 70% of frames'
    pid=c['id']
    event=f"試合 {match}、phases_of_play index {c['phase']}、前後半区分 {c['period']}、元イベント {c['event']}、元姿勢フレーム {c['first']}–{c['last']}"
    condition=f"SkillCorner/PySport MIT。姿勢25 Hz・イベント10 Hz、5/2倍して半フレームは後ろへ丸める。基準は姿勢フレーム {c['base']}（元イベント開始の近似。球接触の確定ではない）。XYは提供元のピッチ中央原点・長辺X/短辺Y・m。選手Zは体内の相対高さなのでCSVには入れず再現JSONに原値を保持。球Zは提供元推定値。元のXY追跡は10 Hzから25 Hzへ補間済み（本処理では補間なし）。ZIP SHA-256 {source_hash}。"
    note=f"元注釈 {c['label']}（{c['start']} → {c['end']}）。匿名対象P1の骨盤・足首・球を {n} 標本収録。欠測標本数: {dict(missing)}。映像由来推定値であり、靴面・接地・接触力は判別していない。確認担当が観測と適用範囲を照合すること。"
    record=dict(kind='series',playId=pid,title=f"SkillCorner {match} PH{c['phase']} {c['label']}・時系列",origin='映像推定',source=provenance['pose_url'],locator=event,conditions=condition,notes=note,csv=csvstream.getvalue(),status='未確認',review='')
    return dict(record=record,source=dict(**provenance,match=match,phase=c['phase'],period=c['period'],event=c['event'],frames=[c['first'],c['last']],base=c['base'],missing=dict(missing)),replay=dict(fps=FPS,joints=JOINTS,frames=frames)),None

def collect(cache,output,limit):
    cache.mkdir(parents=True,exist_ok=True)
    index_path=output/'index.json'
    index=json.loads(index_path.read_text()) if index_path.exists() else dict(schema=SCHEMA,batches=[],done=[],rejected=[])
    if index['schema']!=SCHEMA:raise ValueError('unknown index')
    done=set(index['done'])|{r['id'] for r in index['rejected']}
    successes=[]; rejected=[]
    for match,expected in MATCHES.items():
        sources={}
        for name in ('phases_of_play','dynamic_events'):
            file=f'{match}_{name}.csv'; path=cache/file
            url=f'{GH}/{TRACK_COMMIT}/data/matches/{match}/{file}'
            download(url,path);sources[name]=(path,url)
        queue=list(candidates(match,table(sources['phases_of_play'][0]),table(sources['dynamic_events'][0]),done))
        priority=set(json.loads((Path(__file__).parent/'priority-phases.json').read_text()))
        queue.sort(key=lambda c:(c['id'] not in priority,c['first']))
        if not queue:continue
        archive=cache/f'{match}.zip'; url=f'{HF}/resolve/{POSE_COMMIT}/raw/{match}.jsonl.zip'
        download(url,archive)
        digest=sha(archive)
        if digest!=expected:raise ValueError(f'{match}: ZIP checksum mismatch')
        # One sequential read for up to 4x requested candidates, never one ZIP read per play.
        selected=queue[:4*(limit-len(successes))]
        rows=read_windows(archive,match,selected)
        prov=dict(pose_url=url,pose_sha256=digest,tables=[dict(url=u,sha256=sha(p)) for p,u in sources.values()],license='MIT',credit='SkillCorner / PySport')
        for c in selected:
            item,reason=render(c,rows,match,digest,prov)
            if item:successes.append(item)
            else:rejected.append(dict(id=c['id'],reason=reason))
            if len(successes)==limit:break
        if len(successes)==limit:break
    publish(output,index,successes,rejected)

def publish(output,index,successes,rejected):
    index_path=output/'index.json'
    if successes:
        batch_id=f"batch-{len(index['batches'])+1:05d}"
        records=[]
        for item in successes:
            pid=item['record']['playId']
            replay=output/'replays'/f'{pid}.json';write(replay,item.pop('replay'))
            item['replay_sha256']=sha(replay);item['replay_path']=f'replays/{pid}.json'
            records.append(item)
        path=output/'batches'/f'{batch_id}.json';write(path,dict(schema=SCHEMA,batch_id=batch_id,items=records))
        entry=dict(id=batch_id,count=len(records),sha256=sha(path))
        if all(item['source'].get('gk_evidence') for item in records):entry['specialist']='gk'
        index['batches'].append(entry)
        index['done'].extend(item['record']['playId'] for item in records)
    index['rejected'].extend(rejected)
    if successes or rejected or not index_path.exists():write(index_path,index)
    print(f'Collected {len(successes)}; rejected {len(rejected)}; total {len(index["done"])}; successful items are candidates, not archive-approved motion records.')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--cache',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--limit',type=int,default=10)
    a=p.parse_args()
    if not 1<=a.limit<=20:p.error('limit must be 1..20')
    collect(a.cache,a.output,a.limit)
