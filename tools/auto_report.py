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
if len(rows) != 100 or len(keys) != 100:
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
report = '\n'.join(lines)
(folder/'report.md').write_text(report)
print(report)
