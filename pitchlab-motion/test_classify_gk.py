import json,tempfile,unittest
from pathlib import Path
from collect import write,sha
from classify_gk import classify,analyze
JOINTS=['midHip','neck','lWrist','rWrist','lAnkle','rAnkle','lHeel','rHeel','lBigToe','rBigToe','lSmallToe','rSmallToe']
def fixture(mode='catch'):
    frames=[]
    for f in range(81):
        bx=(f-40)*.2 if f<40 else 0
        by=(f-40)*.2 if mode=='deflect' and f>40 else 0
        if mode=='foot' and f>40:by=(f-40)*.2
        if mode=='unknown':bx+=10
        y=max(0,f-20)*.06 if mode=='dive' else 0
        hip=[0,y,0,1];neck=[.45,y,.05,1] if mode=='dive' and 39<=f<=44 else [0,y,.5,1]
        hands=[[2,-.1,.5,1],[2,.1,.5,1]] if mode=='foot' else [[0,-.1,.5,1],[0,.1,.5,1]]
        feet=[[0,-.1,-.5,1],[0,.1,-.5,1]] if mode=='foot' else [[2,-.1,-.5,1],[2,.1,-.5,1]]
        frames.append([f,f/25,[bx,by,0],{'P1':[hip,neck,*hands,*feet,*feet,*feet,*feet]}])
    item={'record':{'playId':'SC-1925299-GK8_317'},'source':{'gk_evidence':'shot_to_gk_recovery_candidate','base':40,'shot_frame':10,'frames':[0,80]},'replay_sha256':'a'*64}
    return item,{'fps':25,'joints':JOINTS,'frames':frames}
class TestGKAnalysis(unittest.TestCase):
    def test_heuristic_labels(self):
        for mode,label in [('catch','catching_candidate'),('foot','foot_save_candidate'),('deflect','hand_deflection_candidate'),('unknown','unknown')]:
            i,d=fixture(mode);self.assertEqual(classify(i,d)['contact_action']['label'],label,mode)
        i,d=fixture('dive');self.assertEqual(classify(i,d)['posture']['label'],'diving_candidate')
        self.assertEqual(classify(i,d)['punching_vs_open_hand'],'unknown_not_observable')
    def test_missing_or_large_error_remains_unknown(self):
        i,d=fixture()
        for f in d['frames']:
            for p in f[3]['P1']:p[3]=99
        row=classify(i,d);self.assertEqual(row['contact_action']['label'],'unknown');self.assertEqual(row['posture']['label'],'unknown')
        i,d=fixture();i['record']['playId']='MET-1-GK40';i['source']['gk_evidence']='annotated_save'
        d={'kind':'tracks','fps':25,'frames':[[f,f/25,[0,0],{'P1':[0,0]}] for f in range(81)]}
        row=classify(i,d);self.assertEqual(row['contact_action']['label'],'unknown');self.assertEqual(row['posture']['reason'],'horizontal_tracking_only_no_joints')
    def test_append_only_and_checksum(self):
        i,d=fixture()
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp);pid=i['record']['playId'];i['replay_path']=f'replays/{pid}.json'
            replay=out/i['replay_path'];write(replay,d);i['replay_sha256']=sha(replay)
            batch=out/'batches/batch-00001.json';write(batch,{'batch_id':'batch-00001','items':[i]})
            idx=out/'index.json';write(idx,{'batches':[{'id':'batch-00001','count':1,'specialist':'gk','sha256':sha(batch)}]})
            originals=[sha(x) for x in (idx,batch,replay)]
            analyze(out);derived=out/'gk-analysis-v1/index.json';first=sha(derived);analyze(out)
            self.assertEqual(sha(derived),first);self.assertEqual(originals,[sha(x) for x in (idx,batch,replay)])
            self.assertEqual(len(json.loads(derived.read_text())['items']),1)
            derived.unlink();replay.write_text('{}')
            with self.assertRaises(ValueError):analyze(out)
if __name__=='__main__':unittest.main()
