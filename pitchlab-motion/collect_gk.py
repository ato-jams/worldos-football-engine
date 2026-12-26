"""Goalkeeper-save specialist: annotated saves and explicitly unconfirmed shot/recovery windows."""
import argparse, csv, hashlib, io, json, math, re, time
from pathlib import Path
from collect import (GH, HF, TRACK_COMMIT, POSE_COMMIT, MATCHES, SCHEMA,
                     download, sha, table, pose, read_windows, render as render_pose, publish, write)
from collect_tracking import SOURCES, read_tracks, render as render_tracking

MET_COMMIT='e706dd506b360d69d9d123d5b8026e7294b13996'
MET_ROOT=f'https://raw.githubusercontent.com/metrica-sports/sample-data/{MET_COMMIT}/data'
MET_BLOBS={
    1:{'RawEventsData.csv':'3c426dd4f442dd433bccf89e3634f91aa310cd8f',
       'RawTrackingData_Home_Team.csv':'ce2e91c0e633426cec1146f4e728b72417454e3d',
       'RawTrackingData_Away_Team.csv':'ff409a5680fd75acc7cebcf786827214c687478b'},
    2:{'RawEventsData.csv':'decccd47c1d53960d290cb6679337eec83a8a97f',
       'RawTrackingData_Home_Team.csv':'8b4d3648888cc8b033e7142919ebaea04f6328e0',
       'RawTrackingData_Away_Team.csv':'e7334d8d762954a215c49e55f211855000243fdc'}}
MET_KEEPER={'Home':'Player11','Away':'Player25'}
def checked_download(url,path,expected,digest_fn=sha):
    # Fail closed: a bad cache/download is discarded, never accepted as evidence.
    for attempt in range(2):
        download(url,path)
        actual=digest_fn(path)
        if actual==expected:return
        path.unlink(missing_ok=True)
    raise ValueError(f"source checksum mismatch: {path.name}, expected {expected}, got {actual}")

def git_blob_hash(path):
    h=hashlib.sha1(f'blob {path.stat().st_size}\0'.encode())
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1024**2),b''):h.update(b)
    return h.hexdigest()
def met_file(cache, game, kind):
    name=f'Sample_Game_{game}_{kind}'
    path=cache/name
    url=f'{MET_ROOT}/Sample_Game_{game}/{name}'
    checked_download(url,path,MET_BLOBS[game][kind],git_blob_hash)
    return path,url

class SourceHealth:
    def __init__(self,cache):
        self.path=cache/'gk-source-health.json'
        self.entries=json.loads(self.path.read_text()).get('issues',{}) if self.path.exists() else {}
    def cooling(self,key):return self.entries.get(key,{}).get('retry_after_unix',0)>time.time()
    def fail(self,key,e):
        self.entries[key]=dict(reason=str(e)[:400],retry_after_unix=int(time.time())+600)
        write(self.path,dict(schema='pitchlab-gk-source-health/v1',issues=self.entries))
        print(f'::warning::GK source quarantined temporarily: {key}: {e}')
    def clear(self,key):
        if key in self.entries:
            del self.entries[key];write(self.path,dict(schema='pitchlab-gk-source-health/v1',issues=self.entries))

def met_candidates(game, events, done):
    shots=[e for e in events if e['Type']=='SHOT' and e['Subtype']=='ON TARGET-SAVED']
    saves=[e for e in events if e['Type']=='RECOVERY' and e['Subtype']=='SAVED' and MET_KEEPER.get(e['Team'])==e['From']]
    for shot in shots:
        ss,se=int(shot['Start Frame']),int(shot['End Frame'])
        options=[e for e in saves if e['Period']==shot['Period'] and e['Team']!=shot['Team'] and ss<=int(e['Start Frame']) and abs(int(e['Start Frame'])-se)<=12]
        if len(options)!=1:continue
        e=options[0];base=int(e['Start Frame'])
        # Refuse ambiguous many-to-one event correspondence.
        if sum(q['Period']==e['Period'] and q['Team']!=e['Team'] and int(q['Start Frame'])<=base and abs(base-int(q['End Frame']))<=12 for q in shots)!=1:continue
        pid=f'MET-{game}-GK{base}'
        if pid in done:continue
        yield dict(id=pid,period=int(e['Period']),team=e['Team'],player=e['From'],shot=ss,shot_end=se,base=base,first=max(1,ss-38),last=max(se,base)+38)

def met_xy(x,y):
    try:x,y=float(x),float(y)
    except (ValueError,TypeError):return None
    if not all(math.isfinite(v) and 0<=v<=1 for v in (x,y)):return None
    return [(x-.5)*105,(.5-y)*68]
def met_rows(path, selected):
    wanted={f for c in selected for f in range(c['first'],c['last']+1)}
    if not wanted:return {}
    out={};last=max(wanted)
    with path.open(encoding='utf-8-sig',newline='') as f:
        r=csv.reader(f);next(r);next(r);head=next(r)
        player=head.index(selected[0]['player']);ball=head.index('Ball')
        for row in r:
            try:frame=int(row[1])
            except (IndexError,ValueError):continue
            if frame>last:break
            if frame in wanted:
                if frame in out:raise ValueError('duplicate Metrica frame')
                out[frame]=(int(row[0]),float(row[2]),met_xy(row[player],row[player+1]),met_xy(row[ball],row[ball+1]))
    return out
def met_render(game,c,rows,path,url,event_path,event_url):
    frames=[];missing={'P1':0,'ball':0};out=io.StringIO(newline='');w=csv.writer(out,lineterminator='\n')
    w.writerow(['frame','time_s','ball_x_m','ball_y_m','note'])
    if c['base'] not in rows or rows[c['base']][0]!=c['period']:return None,'save frame missing'
    # Keep only same-period contiguous samples around the annotation.
    first,last=c['base'],c['base']
    while first>c['first'] and first-1 in rows and rows[first-1][0]==c['period']:first-=1
    while last<c['last'] and last+1 in rows and rows[last+1][0]==c['period']:last+=1
    if first>c['shot'] or last-first<25:return None,'shot/save window incomplete'
    center=rows[c['base']][2]
    if center is None or abs(center[0])<36 or abs(center[1])>22:return None,'keeper position not observed near goal at save'
    for frame in range(first,last+1):
        _,t,p,b=rows[frame];elapsed=(frame-c['base'])/25
        if p is None:missing['P1']+=1
        if b is None:missing['ball']+=1
        note=f'P1追跡点XY={p[0]:.5f},{p[1]:.5f} m' if p else 'P1追跡点欠測'
        if b is None:note+=' / 球欠測'
        w.writerow([frame,f'{elapsed:.2f}',*(b or [None,None]),note])
        frames.append([frame,elapsed,b,{'P1':p} if p else {},t])
    if len(frames)-missing['P1']<math.ceil(.7*len(frames)):return None,'keeper coverage below 70%'
    if not any(r[2] is not None and r[3] for r in frames if abs(r[0]-c['base'])<=12):return None,'no simultaneous ball and keeper around annotation'
    record=dict(kind='series',playId=c['id'],title=f'Metrica Game {game} GKセーブ（提供元注釈）',origin='映像推定',source=url,
        locator=f'Sample Game {game} period {c["period"]}, SHOT ON TARGET-SAVED frame {c["shot"]}–{c["shot_end"]}, RECOVERY SAVED frame {c["base"]}, tracking {first}–{last}',
        conditions=f'Metrica Sports Sample Data（出典明記）。25 Hz水平追跡。105×68 m、X=(x−0.5)×105、Y=(0.5−y)×68。基準は追跡フレーム {c["base"]}（RECOVERY SAVED注釈、厳密な手接触時刻ではない）。球高・関節なし。入力Git blob固定、元ファイルSHA-256 {sha(path)}。',
        notes=f'提供元がSHOT ON TARGET-SAVEDとRECOVERY SAVEDを付与した一致イベント。匿名GK追跡点P1と球のXYのみ。欠測 {missing}。手・足・ダイブ・捕球/弾き・接触時刻は確定せず、確認担当が照合する。',csv=out.getvalue(),status='未確認',review='')
    source=dict(match=str(game),phase=str(c['base']),period=c['period'],event=str(c['shot']),frames=[first,last],base=c['base'],missing=missing,tracking_url=url,tracking_sha256=sha(path),tracking_blob=MET_BLOBS[game][f'RawTrackingData_{c["team"]}_Team.csv'],event_url=event_url,event_sha256=sha(event_path),event_blob=MET_BLOBS[game]['RawEventsData.csv'],license='Metrica public sample attribution',credit='Metrica Sports',gk_evidence='annotated_save',team=c['team'],shot_frame=c['shot'],shot_end=c['shot_end'],recovery_frame=c['base'])
    return dict(record=record,source=source,replay=dict(fps=25,kind='tracks',frames=frames)),None

def sc_candidates(match, events, periods, pose_mode, done):
    by_period={}
    for e in events:
        if e['event_type']=='player_possession':by_period.setdefault(int(e['period']),[]).append(e)
    for period, seq in by_period.items():
        if period not in (1,2) or period not in periods:continue
        seq.sort(key=lambda e:(int(e['frame_start']),int(e['frame_end']),e['event_id']))
        lower,upper=periods[period]
        for i,shot in enumerate(seq):
            if shot['end_type']!='shot' or shot['lead_to_goal']!='False' or shot['game_interruption_after']:continue
            if not re.fullmatch(r'\d+_\d+',shot['event_id']):continue
            t=int(shot['frame_end'])
            # First following possession: no intervening defender/shooter.
            nexts=[e for e in seq[i+1:] if int(e['frame_start'])>=t and int(e['frame_start'])<=t+25]
            if not nexts:continue
            k=nexts[0];r=int(k['frame_start'])
            if len(nexts)>1 and int(nexts[1]['frame_start'])==r:continue
            if k['player_position']!='GK' or not k['player_id'].isdigit() or k['team_id']==shot['team_id'] or k['start_type']!='recovery':continue
            if r<=t or not lower<=t<=r<=upper:continue
            pid=f'SC-{match}-GK{shot["event_id"]}'
            if pid in done:continue
            # 1.5 seconds before the shot and after recovery, bounded by period.
            a,b=max(lower,t-15),min(upper,r+15)
            conv=pose if pose_mode else int
            if conv(b)-conv(a)<(25 if pose_mode else 10):continue
            yield dict(id=pid,phase=shot['phase_index'],period=period,player=int(k['player_id']),event=shot['event_id'],first=conv(a),last=conv(b),base=conv(r),label='GKセーブ候補',subtype='shot_to_gk_recovery',start='shot',end='GK recovery',shot_frame=t,recovery_frame=r,recovery_event=k['event_id'])

def sc_render(c, rows, match, prov, pose_mode):
    item,reason=(render_pose(c,rows,match,prov['pose_sha256'],prov) if pose_mode else render_tracking(c,rows,match,prov))
    if not item:return item,reason
    replay=item['replay'];fps=replay['fps']
    if not any(f[2] is not None and f[3] for f in replay['frames'] if abs(f[0]-c['base'])<=math.ceil(.5*fps)):
        return None,'no simultaneous keeper and ball within 0.5s of recovery annotation'
    item['source'].update(gk_evidence='shot_to_gk_recovery_candidate',shot_frame=c['shot_frame'],recovery_frame=c['recovery_frame'],recovery_event=c['recovery_event'])
    r=item['record']; r['title']=f'SkillCorner {match} GKセーブ候補（'+('3D姿勢' if pose_mode else '水平追跡')+'）'
    r['locator']+=f'、GK回収イベント {c["recovery_event"]}（10 Hz F{c["recovery_frame"]}）、シュート終了F{c["shot_frame"]}'
    r['conditions']+=' 基準はGK回収注釈の開始近似。セーブ成功・手接触の確定ではない。'
    r['notes']+=' 相手シュートの後、別選手の保持を挟まず2.5秒以内にGK recoveryが記録され、回収周辺に球とGKの同時標本あり。ブロック後の回収・球の回収だけの可能性あり。セーブ候補として未確認。'
    return item,None

def collect(cache, output, limit):
    cache.mkdir(parents=True,exist_ok=True)
    ip=output/'index.json';index=json.loads(ip.read_text()) if ip.exists() else dict(schema=SCHEMA,batches=[],done=[],rejected=[])
    if index['schema']!=SCHEMA:raise ValueError('wrong schema')
    done=set(index['done'])|{r['id'] for r in index['rejected']};ok=[];bad=[]
    def record(c,item,reason):
        if item:ok.append(item)
        else:bad.append(dict(id=c['id'],reason=reason))
        done.add(c['id'])
    health=SourceHealth(cache)
    source_errors=(OSError,ValueError,KeyError,IndexError,TypeError)
    # Confirmed provider annotation first. Only derived windows, never whole raw files.
    for game in MET_BLOBS:
        event_key=f'MET-{game}-events'
        if health.cooling(event_key):continue
        try:
            ep,eu=met_file(cache,game,'RawEventsData.csv')
            queue=list(met_candidates(game,table(ep),done))
            health.clear(event_key)
        except source_errors as e:health.fail(event_key,e);continue
        for team in ('Home','Away'):
            selected=[c for c in queue if c['team']==team]
            if not selected:continue
            team_key=f'MET-{game}-{team}'
            if health.cooling(team_key):continue
            try:
                tp,tu=met_file(cache,game,f'RawTrackingData_{team}_Team.csv')
                rows=met_rows(tp,selected)
                health.clear(team_key)
            except source_errors as e:health.fail(team_key,e);continue
            for c in selected:
                item,reason=met_render(game,c,rows,tp,tu,ep,eu);record(c,item,reason)
                if len(ok)>=limit:publish(output,index,ok,bad);return
    # 25 Hz pose first, then other previously licensed 10 Hz tracking matches.
    for match,digest in list(MATCHES.items())+list(SOURCES.items()):
        source_key='SC-'+match
        if health.cooling(source_key):continue
        pose_mode=match in MATCHES
        refs={}
        try:
            for typ,ext in [('dynamic_events','csv'),('match','json')]:
                name=f'{match}_{typ}.{ext}';path=cache/name;url=f'{GH}/{TRACK_COMMIT}/data/matches/{match}/{name}'
                download(url,path);refs[typ]=(path,url)
            metadata=json.loads(refs['match'][0].read_text())
            periods={p['period']:(p['start_frame'],p['end_frame']) for p in metadata['match_periods']}
            queue=list(sc_candidates(match,table(refs['dynamic_events'][0]),periods,pose_mode,done))
            if not queue:health.clear(source_key);continue
            selected=queue[:4*(limit-len(ok))]
            prov=dict(tables=[dict(url=u,sha256=sha(p)) for p,u in refs.values()],license='MIT',credit='SkillCorner / PySport')
            if pose_mode:
                name=f'{match}.zip';path=cache/name;url=f'{HF}/resolve/{POSE_COMMIT}/raw/{match}.jsonl.zip'
                checked_download(url,path,digest)
                rows=read_windows(path,match,selected);prov.update(pose_url=url,pose_sha256=digest)
            else:
                name=f'{match}_tracking_extrapolated.jsonl';path=cache/name;url=f'https://media.githubusercontent.com/media/SkillCorner/opendata/{TRACK_COMMIT}/data/matches/{match}/{name}'
                checked_download(url,path,digest)
                rows=read_tracks(path,selected);prov.update(tracking_url=url,tracking_sha256=digest)
            health.clear(source_key)
        except source_errors as e:health.fail(source_key,e);continue
        for c in selected:
            item,reason=sc_render(c,rows,match,prov,pose_mode);record(c,item,reason)
            if len(ok)>=limit:publish(output,index,ok,bad);return
    publish(output,index,ok,bad)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--cache',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--limit',type=int,default=10);a=p.parse_args()
    if not 1<=a.limit<=20:p.error('limit must be 1..20')
    collect(a.cache,a.output,a.limit)
