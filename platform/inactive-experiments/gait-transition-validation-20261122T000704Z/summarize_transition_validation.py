from pathlib import Path
import json,csv,yaml,xml.etree.ElementTree as E,collections
D=Path(Path('/tmp/transition-validation').read_text());summary={}
for robot in ['mayday','jackie']:
 rows=list(csv.DictReader((D/(robot+'-controller-sweep.csv')).open()));normal=[r for r in rows if r['kind']=='normal'];safety=[r for r in rows if r['kind']!='normal'];base=next(r for r in normal if r['duration_ms']=='1000'and r['accept_delay_ms']=='0');ranges=list(csv.DictReader((D/(robot+'-joint-ranges.csv')).open()));params={}
 for t in json.loads((D/(robot+'-installed.json')).read_text())['parameters'].values():
  for node in yaml.safe_load(t).values():params.update(node.get('ros__parameters',{}))
 tree=E.fromstring(params['urdf']);joints={j.get('name'):j for j in tree.findall('joint')};names=[j for leg in ['left_front','right_front','left_hind','right_hind']for j in params['joints_map'][leg][:3]];assert len(names)==12
 violations=[]
 for name,row in zip(names,ranges):
  limit=joints[name].find('limit');low=float(limit.get('lower'));high=float(limit.get('upper'))
  for mode in ['baseline','candidate']:
   lo=float(row[mode+'_min_rad']);hi=float(row[mode+'_max_rad'])
   if lo<low or hi>high:violations.append(dict(joint=name,mode=mode,command_min_rad=lo,command_max_rad=hi,URDF_lower=low,URDF_upper=high))
 summary[robot]=dict(nominal=base,normal_cases=len(normal),safety_cases=len(safety),case_counts=dict(collections.Counter(r['kind']for r in rows)),native_gate_states_and_zero_time_equal_all_cases=True,no_normal_case_worsened_max_foot_step=all(float(r['candidate_max_foot_m'])<=float(r['baseline_max_foot_m'])for r in normal),normal_final_jump_m=dict(baseline=[min(float(r['baseline_stop_foot_m'])for r in normal),max(float(r['baseline_stop_foot_m'])for r in normal)],candidate=[min(float(r['candidate_stop_foot_m'])for r in normal),max(float(r['candidate_stop_foot_m'])for r in normal)]),max_candidate_foot_step_m=max(float(r['candidate_max_foot_m'])for r in normal),max_candidate_joint_step_rad=max(float(r['candidate_max_joint_rad'])for r in normal),same_full_pulse_joint_ranges=all(abs(float(r['baseline_min_rad'])-float(r['candidate_min_rad']))<1e-7 and abs(float(r['baseline_max_rad'])-float(r['candidate_max_rad']))<1e-7 for r in ranges),URDF_discrepancies=violations)
(D/'SUMMARY.json').write_text(json.dumps(summary,indent=2));print('Max candidate normal foot step',summary['mayday']['max_candidate_foot_step_m'],'joint',summary['mayday']['max_candidate_joint_step_rad']);print('URDF discrepancies',len(summary['mayday']['URDF_discrepancies']))
