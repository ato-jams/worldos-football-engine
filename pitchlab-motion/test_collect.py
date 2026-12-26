import unittest, tempfile, zipfile, json, csv, io
from pathlib import Path
from collect import candidates, read_windows, render, pose, finite_xyz
class TestCollection(unittest.TestCase):
    def test_candidates_dedupe(self):
        phase={'index':'8','frame_start':'100','frame_end':'150','period':'1','team_in_possession_phase_type':'create'}
        event={'phase_index':'8','player_id':'12','period':'1','event_type':'player_possession','frame_start':'110','frame_end':'130','event_id':'8_22','start_type':'pass_reception','end_type':'pass'}
        c=list(candidates('123',[phase],[event],set()))[0]
        self.assertEqual(c['base'],275)
        self.assertEqual(list(candidates('123',[phase],[event],{'SC-123-PH8'})),[])
        rows={}
        for i in range(c['first'],c['last']+1):
            rows[i]={'frame':i,'period':1,'timestamp':i/25,'player_data':[{'player_id':12,'is_detected':True,'joints':{'midHip':{'xyz':[1,2,3],'p90_mae_cm':1}}}],'ball_data':{'is_detected':False}}
        item,reason=render(c,rows,'123','a'*64,{'pose_url':'https://example.invalid'})
        self.assertIsNone(reason)
        table=list(csv.DictReader(io.StringIO(item['record']['csv'])))
        self.assertEqual(len([r for r in table if float(r['time_s'])==0]),1)
        self.assertEqual(table[0]['ball_x_m'],'')
        self.assertNotIn('pelvis_z_m',table[0])
        self.assertEqual(item['replay']['frames'][0][3]['P1'][16][2],3)
        self.assertEqual(set(item['replay']['frames'][0][3]),{'P1'})
        rows.pop(c['first'])
        self.assertIsNone(render(c,rows,'123','a'*64,{'pose_url':'x'})[0])
    def test_source_zip(self):
        with tempfile.TemporaryDirectory() as tmp:
            file=Path(tmp)/'123.zip'
            with zipfile.ZipFile(file,'w') as z:z.writestr('123.jsonl','\n'.join(json.dumps({'frame':j}) for j in range(10)))
            self.assertEqual(set(read_windows(file,'123',[{'first':2,'last':4}])),{2,3,4})
        self.assertEqual(pose(1),3);self.assertIsNone(finite_xyz([1,2,float('nan')]))
if __name__=='__main__':unittest.main()
