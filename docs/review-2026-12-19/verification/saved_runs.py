"""From the reviewed isaac-tests repository run python ../verification/saved_runs.py.
Offline audit at 14ce60e. Reads saved results. No camera, robot or simulator required.
"""
from pathlib import Path
import json
import re
from collections import Counter

def station(enabled):
    tag = 'station' if enabled else 'nostation'
    log = Path('logs',f'sort-bench-classify-v2-{tag}.log').read_text(errors='replace')
    meta = json.loads(Path('logs',f'sort-bench-v1-classify-v2-{tag}-noise-seed300-picks.json').read_text())
    s = meta['summary']
    layouts = re.findall(r'^RESULT layout (\d+): .*?; ([\d.]+) s simulated; pads: (\d+) placed, (\d+) unknown .*?, (\d+) wrong', log, re.M)
    assert len(layouts)==5 and bool(meta['station'])==enabled
    by_seed = {meta['seed0']+int(l): int(p)-int(u)-int(w) for l,t,p,u,w in layouts}
    good = sum(by_seed.values())
    assert good==s['placed_by_truth']-len(s['unknown_by_truth'])-len(s['wrong_by_truth'])
    print(tag, 'correct by seed',by_seed,'total',good,'unknown',len(s['unknown_by_truth']),
          'wrong',len(s['wrong_by_truth']),'off pad',50-s['placed_by_truth'])

print('Station study, 5 x 10 simulated phones per condition, existing pad criterion')
station(False)
station(True)
print('Saved sixty-phone scenarios from different revisions. Descriptive comparison only.')
for scenario in ['sixty','sixty_cap8']:
    d=json.loads(Path('results/scenarios',scenario+'-100.json').read_text())
    s=d['summary']
    ids=Counter(r['held'] for r in d['records'] if r['ok'])
    assert None not in ids and sum(ids.values())==s['picks_ok']
    states=Counter(f['state'] for f in d['finals'].values())
    correct=sum(f['state']=='pad:'+f['brand'] for f in d['finals'].values())
    assert correct==s['placed']-s['unknown']-s['wrong_pad']
    print(scenario, d['git'], 'input',d['n_phones'], 'OKs',sum(ids.values()),'distinct held IDs',len(ids),
          'repeated IDs', {k:v for k,v in ids.items() if v>1}, 'matching zone',correct, 'unknown',states['pad:unknown'],
          'including correct other', states['pad:other'], 'stray',states['stray'],'left',states['left'],
          'operator items from final states', s['operator_items'])
    assert correct+states['pad:unknown']+states['stray']+states['left']==d['n_phones']
print('Additional mixed-feed and spill cases, one saved run each')
for scenario in ['clutter','dumped_spill']:
    d=json.loads(Path('results/scenarios',scenario+'-100.json').read_text())
    s=d['summary']
    states=Counter(f['state'] for f in d['finals'].values())
    matched=sum(f['state']=='pad:'+f['brand'] for f in d['finals'].values())
    nonphones=Counter(r['held'] for r in d['records'] if (r.get('held') or '').startswith('/World/clutter/'))
    assert len(nonphones)==s['clutter_gripped']
    assert matched==s['placed']-s['unknown']-s['wrong_pad']
    print(scenario,d['git'],'N',d['n_phones'],'matching zone',matched,'unknown',s['unknown'],
          'wrong',s['wrong_pad'],'left',states['left'],'fell',states['fell'],
          're-sorted',d['loop_report']['strays_sorted'],'non-phones',len(d['clutter_finals']),
          'non-phone grips',dict(nonphones),'distinct non-phones gripped',len(nonphones))
