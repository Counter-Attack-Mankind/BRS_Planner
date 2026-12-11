"""Export uniform samples and exact events without inventing velocities."""
import json, csv, argparse
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('response');p.add_argument('output_prefix');a=p.parse_args()
j=json.loads(Path(a.response).read_text(encoding='utf-8-sig'))
if not j.get('success'):raise SystemExit('No valid path: '+j.get('status','unknown'))
for name,fields in [('samples',['s','x','y','yaw','kappa','direction']),('events',['s','x','y','yaw','gear_before','gear_after','kappa_before','kappa_after','type'])]:
 path=Path(a.output_prefix+'_'+name+'.csv');path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('w',newline='',encoding='utf-8') as f:
  writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(j[name])
 print(path)
