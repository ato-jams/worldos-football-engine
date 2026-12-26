import copy, tempfile, unittest
from pathlib import Path
from collect import SCHEMA, write, publish, sha
from merge_checkpoint import merge, read

class CheckpointTest(unittest.TestCase):
    def test_concurrent_checkpoints(self):
        with tempfile.TemporaryDirectory() as root:
            root=Path(root); output=root/'out'; a=root/'pose'; b=root/'tracking'; base=root/'base.json'
            idx=dict(schema=SCHEMA,batches=[],done=[],rejected=[])
            def candidate(pid):
                return dict(record=dict(playId=pid), source={}, replay=dict(fps=25,frames=[]))
            publish(output,idx,[candidate('previous')],[])
            write(base,idx)
            for stage,pid in [(a,'pose'),(b,'tracking')]:
                publish(stage,copy.deepcopy(idx),[candidate(pid)],[dict(id=pid+'-rejected',reason='test')])
            previous_hash=sha(output/'batches/batch-00001.json')
            self.assertEqual(merge(base,a,output),2)
            self.assertEqual(merge(base,b,output),2)
            self.assertEqual(merge(base,a,output),0)
            final=read(output/'index.json')
            self.assertEqual(final['done'],['previous','pose','tracking'])
            self.assertEqual([x['id'] for x in final['batches']],['batch-00001','batch-00002','batch-00003'])
            self.assertEqual(len(final['rejected']),2)
            self.assertEqual(sha(output/'batches/batch-00001.json'),previous_hash)
            for batch in final['batches']:
                self.assertEqual(sha(output/'batches'/f"{batch['id']}.json"),batch['sha256'])
            (b/'replays/tracking.json').write_text('tampered')
            with self.assertRaises(ValueError): merge(base,b,output)
if __name__=='__main__': unittest.main()
