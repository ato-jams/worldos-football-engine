import json,tempfile,unittest
from pathlib import Path
import numpy as np
from learning_dataset import convert,split,match_key,SPLITS,steps,sample_at,validate_shard,FrameEncoder,iter_samples,SCHEMA,METHOD,SPLIT_VERSION
from full_match import catalog,JOINTS
from collect import sha,write
def roster():
    return {"2":{"team":"away","role":"gk","role_source":"test"},"1":{"team":"home","role":"field","role_source":"test"}}
def row(f,p=1,missing=False,kind="pose"):
    return dict(frame=f,period=p,ball_data=dict(x=f,y=1,z=2,is_detected=not missing),
      player_data=[dict(player_id=n,x=f+n,y=0,is_detected=not missing,joints={"midHip":{"xyz":[f,0,1],"p90_mae_cm":50},
         "nose":{"xyz":[f,0,2],"p90_mae_cm":None}}) for n in (2,1)],
      possession={"player_id":1,"group":"home team"})
def read(p): 
    with np.load(p,allow_pickle=False) as a:return {k:a[k] for k in a.files}
class TestLearningDataset(unittest.TestCase):
    def test_all_frames_anchors_gap_and_shard_overlap(self):
        rows=[row(f) for f in range(1,22)]+[row(f) for f in range(23,38)]+[row(f,p=2) for f in range(40,60)]
        rows.insert(0,{"period":None,"frame":0})
        with tempfile.TemporaryDirectory() as t:
            d=Path(t);s,slots,sh=convert(iter(rows),roster(),"pose",10,2,d,core_s=.6)
            self.assertEqual(s["core_frames"],56);self.assertEqual(s["source_rows"],57)
            self.assertEqual(s["eligible_anchors"],56-3*8)
            self.assertEqual(s["other_period_rows"],{"unknown":1})
            self.assertEqual(s["gk_joint_xyz_samples"],56*2)
            self.assertEqual(s["gk_observed_xy_frames"],56)
            self.assertEqual(slots[0]["player_id"],"P002")
            allcore=[];allanchors=[]
            for z in sh:
                a=read(d/z["path"]);lo,hi=validate_shard(a,"pose",10,2)
                allcore+=list(zip(a["period"][lo:hi].tolist(),a["source_frame"][lo:hi].tolist()))
                allanchors+=list(zip(a["period"][a["anchor_index"]].tolist(),a["source_frame"][a["anchor_index"]].tolist()))
            self.assertEqual(allcore,[(r["period"],r["frame"]) for r in rows[1:]])
            self.assertEqual(len(allanchors),len(set(allanchors)))
            self.assertEqual(set(allanchors),{(1,f) for f in list(range(5,18))+list(range(27,34))}|{(2,f) for f in range(44,56)})
    def test_missing_and_no_joint_fabrication(self):
        r=[row(f,missing=(f==7)) for f in range(1,20)]
        with tempfile.TemporaryDirectory() as t:
            d=Path(t);s,slots,sh=convert(iter(r),roster(),"tracking",10,2,d)
            a=read(d/sh[0]["path"])
            self.assertNotIn("joint_xyz",a);self.assertFalse(a["ball_z_mask"].any());self.assertEqual(s["source_ball_z_numeric_samples"],18)
            i=np.where(a["source_frame"]==7)[0][0]
            self.assertTrue(a["player_listed"][i].all());self.assertFalse(a["player_detected"][i].any())
            self.assertFalse(a["player_xy_mask"][i].any());self.assertTrue((a["player_xy"][i]==0).all())
            self.assertFalse(a["ball_xy_mask"][i]);self.assertTrue((a["ball_xy"][i]==0).all())
    def test_causal_input_and_target(self):
        with tempfile.TemporaryDirectory() as t:
            d=Path(t);s,slot,sh=convert(iter([row(f) for f in range(1,21)]),roster(),"pose",25,2,d)
            # Need 10 history + 10 future; short sequence has no eligible anchor.
            self.assertEqual(s["eligible_anchors"],0)
            s,slot,sh=convert(iter([row(f) for f in range(1,31)]),roster(),"pose",25,2,d)
            a=read(d/sh[0]["path"]);idx=int(a["anchor_index"][0]);x=sample_at(a,idx,25)
            self.assertEqual(x["metadata"]["anchor_frame"],11)
            self.assertEqual(x["metadata"]["target_frames"],[12,16,21])
            self.assertEqual(x["input"]["ball_xy"][:,0].tolist(),list(range(1,12)))
            self.assertEqual(x["target"]["ball_xy"][:,0].tolist(),[12,16,21])
            i=JOINTS.index("midHip");j=JOINTS.index("nose")
            self.assertTrue(x["input"]["joint_xyz_mask"][:,0,i].all())
            self.assertTrue(x["input"]["joint_error_mask"][:,0,i].all());self.assertFalse(x["input"]["joint_error_mask"][:,0,j].any())
            self.assertTrue((x["input"]["joint_error_cm"][:,0,i]==50).all())
            self.assertNotIn("action",x["input"]);self.assertNotIn("anchor_index",x["input"])
            before=x["input"]["ball_xy"].copy();a["ball_xy"][idx+1:]=999
            self.assertTrue(np.array_equal(sample_at(a,idx,25)["input"]["ball_xy"],before))
    def test_all_splits_and_no_overlap(self):
        ss=catalog();self.assertEqual(len(ss),22)
        groups={match_key(s):split(s) for s in ss};self.assertEqual(len(groups),22)
        self.assertEqual(set(groups.values()),{"train","validation","test"})
        self.assertEqual({split(s) for s in ss if s["kind"]=="pose"},{"train","test"})
        self.assertEqual(split({"id":"SC-1925299-tracking"}),"train")
        with self.assertRaises(ValueError):split({"id":"SC-9999999-pose"})
    def test_determinism_and_loader(self):
        with tempfile.TemporaryDirectory() as t:
            d=Path(t);rows=[row(f) for f in range(1,18)]
            s1,slots,h1=convert(iter(rows),roster(),"pose",10,2,d)
            s2,slots2,h2=convert(iter(rows),roster(),"pose",10,2,d)
            self.assertEqual(h1,h2);self.assertEqual(s1,s2)
            write(d/"manifest.json",dict(source_id="test",kind="pose",split="train",fps=10,slots=slots,shards=h1))
            self.assertEqual(len(list(iter_samples(d,"train"))),s1["eligible_anchors"])
            self.assertEqual(list(iter_samples(d,"test")),[])
            with (d/h1[0]["path"]).open("ab") as f:f.write(b"x")
            with self.assertRaises(ValueError):list(iter_samples(d))
    def test_duplicate_and_invalid_observation_masks(self):
        with tempfile.TemporaryDirectory() as t:
            d=Path(t)
            with self.assertRaises(ValueError):convert(iter([row(1),row(1)]),roster(),"pose",10,2,d)
            s,_,sh=convert(iter([row(f) for f in range(1,12)]),roster(),"pose",10,2,d)
            a=read(d/sh[0]["path"]);a["player_xy_mask"][0,0]=False
            with self.assertRaises(ValueError):validate_shard(a,"pose",10,2)
if __name__=="__main__":unittest.main()
