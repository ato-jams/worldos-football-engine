import unittest, csv, io
from collect_tracking import candidate_windows,render
class Tracking(unittest.TestCase):
    def test_off_ball(self):
        phase={'index':'1','frame_start':'100','frame_end':'150','period':'1'}
        event={'phase_index':'1','player_id':'12','period':'1','event_type':'off_ball_run','event_subtype':'run','frame_start':'110','frame_end':'130','event_id':'1_22','start_type':'','end_type':''}
        c=list(candidate_windows('123',[phase],[event],set()))[0]
        rows={i:{'frame':i,'period':1,'timestamp':i/10,'player_data':[{'player_id':12,'is_detected':i!=c['first'],'x':1,'y':2}],'ball_data':{'is_detected':False,'x':10,'y':10}} for i in range(c['first'],c['last']+1)}
        item,reason=render(c,rows,'123',{'tracking_url':'https://example.invalid','tracking_sha256':'a'*64})
        self.assertIsNone(reason);table=list(csv.DictReader(io.StringIO(item['record']['csv'])))
        self.assertNotIn('pelvis_x_m',table[0]);self.assertEqual(item['replay']['frames'][0][3],{})
        self.assertEqual(item['replay']['frames'][1][3],{'P1':[1,2]});self.assertEqual(table[0]['ball_x_m'],'')
if __name__=='__main__':unittest.main()
