"""From the reviewed isaac-tests checkout run python ../verification/high40_audit_v1.py."""
from pathlib import Path
from statistics import mean
import json
import re

for mode in ('off', 'every', 'trig'):
    print(mode, 'seed OK pad unknown wrong correct rows lines omitted set_backs covered_saved covered_log lines/OK')
    runs = []
    for seed in (100, 101, 102):
        name = f'high40@a3{mode}-{seed}'
        d = json.loads(Path(f'results/scenarios/{name}.json').read_text())
        lines = Path(f'logs/scenario-{name}.log').read_text(errors='replace').splitlines()
        picks = [l for l in lines if re.match(r'^RESULT pick \d+:', l)]
        s, c = d['summary'], d['cover']
        assert d['cut_short']
        assert s['picks_ok'] == sum(': OK,' in l for l in picks)
        assert s['placed'] == sum(f['state'].startswith('pad:') for f in d['finals'].values())
        ok, pad, unk, wrong = (s[k] for k in ('picks_ok','placed','unknown','wrong_pad'))
        good = pad - unk - wrong
        assert good == sum(f["state"] == "pad:" + f["brand"] for f in d['finals'].values())
        assert len(picks) - c['hovers'] == sum('NOT ONE PHONE' in l for l in picks)
        vals = [ok, pad, unk, wrong, good, c['hovers'], len(picks), len(picks)-c['hovers'],
                sum('NOT ONE PHONE' in l for l in picks), c['covered_skips'],
                sum('SKIPPED' in l and 'covered (wrist view' in l for l in picks), len(picks)/ok]
        print(seed,*vals)
        runs.append(vals)
    print('mean', *(round(mean(col),3) for col in zip(*runs)))
    print('total', *(sum(col) for col in list(zip(*runs))[:-1]))
