import tempfile, unittest
from pathlib import Path
from collect_gk import met_candidates, met_render, met_xy, sc_candidates, sc_render
class TestGK(unittest.TestCase):
    def test_metrica_only_matched_annotated_save(self):
        shot={'Type':'SHOT','Subtype':'ON TARGET-SAVED','Period':'1','Team':'Home','Start Frame':'100','End Frame':'110'}
        save={'Type':'RECOVERY','Subtype':'SAVED','Period':'1','Team':'Away','From':'Player25','Start Frame':'111'}
        valid=list(met_candidates(1,[shot,save],set()));self.assertEqual(len(valid),1)
        self.assertEqual(valid[0]['id'],'MET-1-GK111')
        self.assertEqual(list(met_candidates(1,[{**shot,'Subtype':'OFF TARGET'},save],set())),[])
        self.assertEqual(list(met_candidates(1,[shot,{**save,'From':'Player17'}],set())),[])
        self.assertEqual(list(met_candidates(1,[shot,save],{'MET-1-GK111'})),[])
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'file';path.write_text('fixture')
            c=valid[0];rows={f:(1,f/25,[48,1],[47,1]) for f in range(c['first'],c['last']+1)}
            item,reason=met_render(1,c,rows,path,'url',path,'event')
            self.assertIsNone(reason);self.assertEqual(item['replay']['fps'],25)
            self.assertEqual(item['source']['gk_evidence'],'annotated_save')
            self.assertEqual(item['source']['base'],111)
        self.assertEqual(met_xy(.5,.5),[0,0]);self.assertIsNone(met_xy('NaN',0))
    def test_skillcorner_only_first_gk_recovery_not_goal(self):
        shot=dict(event_type='player_possession',period='1',frame_start='100',frame_end='110',end_type='shot',lead_to_goal='False',game_interruption_after='',event_id='8_9',phase_index='7',team_id='1')
        gk=dict(event_type='player_possession',period='1',frame_start='120',frame_end='125',end_type='pass',event_id='8_10',team_id='2',player_position='GK',player_id='6',start_type='recovery')
        valid=list(sc_candidates('1925299',[shot,gk],{1:(1,500)},True,set()))
        self.assertEqual(len(valid),1);self.assertEqual(valid[0]['base'],300)
        self.assertEqual(valid[0]['id'],'SC-1925299-GK8_9')
        for bad in [{**gk,'team_id':'1'},{**gk,'start_type':'pass_reception'},{**gk,'frame_start':'140'}]:
            self.assertEqual(list(sc_candidates('1925299',[shot,bad],{1:(1,500)},True,set())),[])
        self.assertEqual(list(sc_candidates('1925299',[{**shot,'lead_to_goal':'True'},gk],{1:(1,500)},True,set())),[])
        self.assertEqual(list(sc_candidates('1925299',[shot,{**gk,'frame_start':'115','player_position':'CB'},gk],{1:(1,500)},True,set())),[])
if __name__=='__main__': unittest.main()

class TestSourceIsolation(unittest.TestCase):
    def test_bad_download_never_retained_and_source_cools(self):
        from unittest.mock import patch
        from collect_gk import checked_download,SourceHealth
        from collect import sha
        with tempfile.TemporaryDirectory() as d:
            cache=Path(d);path=cache/'source';correct=cache/'correct';correct.write_bytes(b'valid')
            def fake(url,p):p.write_bytes(b'invalid')
            with patch('collect_gk.download',side_effect=fake) as call:
                with self.assertRaises(ValueError):checked_download('unused',path,sha(correct))
                self.assertEqual(call.call_count,2);self.assertFalse(path.exists())
            h=SourceHealth(cache);h.fail('match-a',ValueError('bad hash'));self.assertTrue(h.cooling('match-a'));self.assertFalse(h.cooling('match-b'));h.clear('match-a');self.assertFalse(h.cooling('match-a'))
