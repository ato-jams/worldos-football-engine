import gzip,json,tempfile,unittest
from pathlib import Path
from full_match import scan,context,catalog,sc_roster,JOINTS,WINDOW_SECONDS
class TestFullMatch(unittest.TestCase):
    def test_every_frame_including_missing_and_nonpossession(self):
        roster={'1':{'team':'home','role':'gk'},'2':{'team':'away','role':'gk'},'3':{'team':'home','role':'field'}}
        def row(f,p=1,det=True,group=None,holder=None):
            return dict(frame=f,period=p,ball_data=dict(x=f,y=1,z=2,is_detected=det),
                possession=dict(group=group,player_id=holder),player_data=[dict(player_id=n,x=f,y=0,is_detected=det,joints={'midHip':{'xyz':[f,0,1],'p90_mae_cm':20}}) for n in (1,2,3)])
        rows=[dict(frame=0,period=None),row(1,group='home team',holder=3),row(2,det=False),row(4,group='away team'),row(102,group='home team'),row(400,p=2)]
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'windows.jsonl.gz'
            s,roles=scan(iter(rows),{1:(1,210),2:(400,401)},roster,10,'pose',path)
            w=[json.loads(line) for line in gzip.open(path,'rt')]
            self.assertEqual(s['period_frames'],5)
            self.assertEqual(s['source_rows'],6)
            self.assertEqual(s['other_period_rows'],{'unknown':1})
            self.assertEqual(sum(x['source_frames'] for x in w),5)
            self.assertEqual(sum(x['missing_inside_expected'] for x in w),207)
            self.assertEqual(s['gk_source_player_frames'],10)
            self.assertEqual(s['gk_observed_xy_frames'],8)
            self.assertEqual(s['gk_joint_xyz_samples'],8)
            self.assertEqual(s['context_player_frames']['holder'],1)
            self.assertEqual(s['context_player_frames']['opponent_out_of_possession'],4)
            self.assertTrue(any(x['source_frames']==0 for x in w))
            self.assertEqual(len(roles),3)
    def test_tracking_no_joints_and_no_possession_inference(self):
        rows=[dict(frame=1,period=1,ball_data={},player_data=[dict(player_id='1',x=0,y=0,is_detected=True,joints={'midHip':{'xyz':[0,0,1]}})],possession={})]
        with tempfile.TemporaryDirectory() as d:
            s,_=scan(iter(rows),{}, {'1':{'team':'home','role':'gk'}},25,'metrica',Path(d)/'w.gz')
            self.assertEqual(s['joint_xyz_samples'],0);self.assertEqual(s['context_player_frames']['unknown'],1)
            self.assertEqual(s['gk_observed_xy_frames'],1)
            self.assertEqual(s['periods'][0]['bounds_source'],'observed_span_only')
    def test_duplicate_frame_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            r=dict(frame=1,period=1,player_data=[])
            with self.assertRaises(ValueError):scan(iter([r,r]),{1:(1,2)},{},10,'tracking',Path(d)/'w.gz')
    def test_neutral_catalog(self):
        ids=[s['id'] for s in catalog()];self.assertEqual(len(ids),22);self.assertEqual(len(set(ids)),22)
if __name__=='__main__':unittest.main()
