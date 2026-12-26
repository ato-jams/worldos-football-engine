"""Merge a staged collector checkpoint into the latest shared append-only index.

Independent collectors never publish their local batch numbers. On a push race,
replay this merge against the new output HEAD without reading the source again.
"""
import argparse, json
from pathlib import Path
from collect import SCHEMA, sha, publish

def read(path):
    return json.loads(path.read_text(encoding='utf-8'))

def check_prefix(before, after):
    if before['schema'] != SCHEMA or after['schema'] != SCHEMA:
        raise ValueError('invalid index schema')
    for key in ('batches', 'done', 'rejected'):
        if after[key][:len(before[key])] != before[key]:
            raise ValueError('index history changed: ' + key)

def merge(base_path, stage, output):
    base = read(base_path)
    staged = read(stage/'index.json')
    current = read(output/'index.json')
    check_prefix(base, staged)
    check_prefix(base, current)
    known = set(current['done']) | {r['id'] for r in current['rejected']}
    expected = staged['done'][len(base['done']):]
    observed = []
    successes, rejected = [], []
    for batch in staged['batches'][len(base['batches']):]:
        path = stage/'batches'/f"{batch['id']}.json"
        if sha(path) != batch['sha256']:
            raise ValueError('staged batch checksum mismatch')
        payload = read(path)
        if payload['schema'] != SCHEMA or payload['batch_id'] != batch['id'] or len(payload['items']) != batch['count']:
            raise ValueError('staged batch metadata mismatch')
        for item in payload['items']:
            pid = item['record']['playId']
            observed.append(pid)
            replay = stage/'replays'/f'{pid}.json'
            if item['replay_path'] != f'replays/{pid}.json' or sha(replay) != item['replay_sha256']:
                raise ValueError('staged replay checksum mismatch')
            if pid in known:
                continue
            item['replay'] = read(replay)
            successes.append(item)
            known.add(pid)
    if observed != expected or len(observed) != len(set(observed)):
        raise ValueError('staged index/record mismatch')
    for item in staged['rejected'][len(base['rejected']):]:
        if item['id'] not in known:
            rejected.append(item)
            known.add(item['id'])
    count = len(successes) + len(rejected)
    if count:
        publish(output, current, successes, rejected)
    return count

if __name__ == '__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--base', type=Path, required=True)
    p.add_argument('--stage', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a=p.parse_args()
    print('Published new accepted/rejected candidates:', merge(a.base, a.stage, a.output))
