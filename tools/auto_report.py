"""Aggregate the five CI shards. Exclude overtime entries from the score target."""
import csv
from pathlib import Path
from statistics import mean

folder = Path('build/study')
rows = []
for file in sorted(folder.glob('*.csv')):
    with file.open() as stream:
        rows.extend(csv.DictReader(stream))
keys = {(r['scenario'],r['route'],r['red'],r['scale']) for r in rows}
from itertools import product

expected = set(product(
    ('control','start','vision','battery','defender'), ('depot','trench'),
    ('false','true'), ('0.90','0.94','1.00','1.02','1.04')))
if len(rows) != len(expected) or keys != expected:
    raise ValueError('Expected 100 distinct cases')
lines = ['# 8817 simulation study', '', 'Only hub entries through 20 seconds count toward 50 and 60. Completion includes overtime.', '']
for group in [('scenario',), ('route','scale'), ('route','red')]:
    lines.extend(['|Group|N|Mean at 20|50+|60+|Complete|Done by 20|Minimum V|', '|---|---:|---:|---:|---:|---:|---:|---:|'])
    def key(row):
        return ' '.join(row[k] if k != 'red' else ('Red' if row[k]=='true' else 'Blue') for k in group)
    for name in sorted(set(map(key, rows))):
        sample = [r for r in rows if key(r)==name]
        scores = [int(r['at20']) for r in sample]
        done = [r for r in sample if r['complete']=='true']
        lines.append(f"|{name}|{len(sample)}|{mean(scores):.2f}|{sum(x>=50 for x in scores)}|{sum(x>=60 for x in scores)}|{len(done)}|{sum(float(r['seconds'])<=20 for r in done)}|{min(float(r['minV']) for r in sample):.2f}|")
    lines.append('')
lines += ['## Paired stress results', '',
          'Each change compares the same route, alliance and pickup factor against control.',
          'On target requires completion by 20 s and at least 50 credited fuel by then.',
          'Recovery counts the routine flag. Contact counts runs with at least one contact.', '',
          '|Scenario|Route|Side|N|Mean change|Worst at 20|On target|Contact|Recovery|',
          '|---|---|---|---:|---:|---:|---:|---:|---:|']
baseline = {(r['route'], r['red'], r['scale']): int(r['at20'])
            for r in rows if r['scenario'] == 'control'}
for scenario, route, red in sorted({k[:3] for k in keys}):
    sample = [r for r in rows if (r['scenario'], r['route'], r['red']) == (scenario, route, red)]
    scores = [int(r['at20']) for r in sample]
    delta = mean(int(r['at20']) - baseline[route, red, r['scale']] for r in sample)
    target = sum(r['complete']=='true' and float(r['seconds'])<=20 and int(r['at20'])>=50 for r in sample)
    contact = sum(int(r['contacts']) > 0 for r in sample)
    recovery = sum(r['recovery']=='true' for r in sample)
    side = 'Red' if red=='true' else 'Blue'
    lines.append(f'|{scenario}|{route}|{side}|{len(sample)}|{delta:+.1f}|{min(scores)}|{target}|{contact}|{recovery}|')
lines.append('')
report = '\n'.join(lines)
(folder/'report.md').write_text(report)
print(report)
