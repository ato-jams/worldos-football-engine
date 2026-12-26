import gzip,json,math,tempfile,unittest
from pathlib import Path
from detect_motion import detect,ChunkWriter,CHANNELS,Segmenter,RULES

def roster():
    return {"1":{"team":"home","role":"field"},"2":{"team":"away","role":"gk"}}
def joint(x,y,z=0,e=5):return {"xyz":[x,y,z],"p90_mae_cm":e}
def row(f,ball=0,p=1,kind="pose",bad=False,missing=False):
    j={"neck":joint(0,0,1),"midHip":joint(0,0,.5),"lShoulder":joint(-.2,0,.8),"rShoulder":joint(.2,0,.8),
       "lHeel":joint(0,0),"lBigToe":joint(.1,0),"rHeel":joint(0,1),"rBigToe":joint(.1,1)}
    if bad:j={k:joint(0,0,0,100) for k in j}
    return dict(frame=f,period=p,ball_data=dict(x=ball,y=0,is_detected=ball is not None),
                player_data=[dict(player_id=i,x=0,y=0,is_detected=not missing,joints=j if kind=="pose" else {}) for i in (1,2)])
def analyze(rows,kind="pose",fps=10):
    data=[];s=detect(iter(rows),roster(),fps,kind,data.append);return s,data
class TestDetection(unittest.TestCase):
    def test_every_sample_and_gap(self):
        rows=[row(f) for f in range(1,9)]+[row(f) for f in range(10,13)]+[row(20,p=2)]
        rows.insert(0,{"period":None,"frame":0})
        s,d=analyze(rows)
        self.assertEqual(s["source_rows"],13)
        self.assertEqual(s["processed_frames"],12)
        self.assertEqual(s["source_discontinuities"],2)
        self.assertEqual(s["other_period_rows"],{"unknown":1})
        for c in CHANNELS:
            self.assertEqual(s["channel_samples"][c],24)
            self.assertEqual(sum(z["samples"] for z in d if z["channel"]==c),24)
        self.assertTrue(all(not (z["start_frame"]<9<z["end_frame"]) for z in d))
        self.assertEqual(s["gk_observed_xy_frames"],12)
    def test_xy_only_never_invents_joints(self):
        s,d=analyze([row(f,ball=0 if f<=10 else (f-10)*.5,kind="tracking") for f in range(1,25)],"tracking")
        self.assertTrue(any(z["state"]=="player_center_xy_proximity_and_ball_velocity_change_candidate" for z in d))
        self.assertTrue(all(z["state"]=="unknown_no_joint_source" for z in d if z["channel"] in ("torso_lean","left_foot_motion","right_foot_motion","shoulder_axis_change")))
        self.assertGreater(s["multiple_player_candidate_frames"],0)
        self.assertGreater(s["gk_contact_candidate_intervals"],0)
    def test_pose_candidate_no_confirmed_contact_and_quality(self):
        rows=[row(f,ball=0 if f<=10 else (f-10)*.5) for f in range(1,25)]
        s,d=analyze(rows)
        cand=[v for v in d if v["state"]=="joint_xy_proximity_and_ball_velocity_change_candidate"]
        self.assertTrue(cand);self.assertTrue(all(v["peak_evidence"]["actual_contact"]=="unknown" for v in cand))
        s,d=analyze([row(f,ball=0 if f<=10 else (f-10)*.5,bad=True) for f in range(1,25)])
        self.assertEqual(s["contact_candidate_intervals"],0)
        self.assertTrue(all(v["state"]=="unknown_joint_evidence" for v in d if v["channel"]=="left_foot_motion"))
    def test_missing_ball_window(self):
        rows=[row(f,ball=None if f==10 else max(f-10,0)*.5) for f in range(1,20)]
        _,d=analyze(rows,"tracking")
        self.assertTrue(all(v["state"].startswith("unknown") for v in d if v["channel"]=="ball_interaction" and v["start_frame"]<=10<=v["end_frame"]))
        self.assertFalse(any(v["state"].endswith("_candidate") and v["start_frame"]<=10<=v["end_frame"] for v in d))
    def test_transition_requires_stable_and_no_gap(self):
        a=[];s=Segmenter(a.append,25,5)
        for f in range(1,9):s.sample(1,f,"1","field","unknown","left_foot_motion","foot_xy_moving" if f<=4 else "foot_xy_near_stationary",1.,None)
        s.finish()
        self.assertEqual(a[-1]["boundary"]["type"],"foot_xy_settling_proxy")
        self.assertEqual(a[-1]["boundary"]["frame"],5)
        self.assertEqual(s.boundary_counts["foot_xy_settling_proxy"],1)
    def test_deterministic_chunks(self):
        _,d=analyze([row(f) for f in range(1,8)])
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);a=ChunkWriter(p,3)
            for z in d:a.emit(z)
            chunks=a.finish({"1":"P001","2":"P002"})
            ob=[json.loads(l) for c in chunks for l in gzip.open(p/c["path"],"rt")]
            self.assertEqual(len(ob),len(d));self.assertTrue(all(z["player_id"] in ("P001","P002") for z in ob))
            self.assertTrue(all(c["records"]<=3 for c in chunks))
            b=ChunkWriter(p,3)
            for z in d:b.emit(z)
            self.assertEqual(chunks,b.finish({"1":"P001","2":"P002"}))
    def test_single_frame(self):
        s,d=analyze([row(3)])
        self.assertEqual(s["processed_frames"],1)
        self.assertEqual(len(d),16)
    def test_duplicate_rejected(self):
        with self.assertRaises(ValueError):analyze([row(1),row(1)])
if __name__=="__main__":unittest.main()
