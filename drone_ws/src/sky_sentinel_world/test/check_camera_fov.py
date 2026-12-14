import sys,math,itertools
from pathlib import Path
r=Path(__file__).resolve().parents[1];sys.path[:0]=[str(r/'scripts'),str(r/'test')]
from device_state import read_configuration,build_model
from test_inspection_assets import rot,invrot
T,G=read_configuration(r/'config/inspection_targets.yaml',r/'config/anomaly_ground_truth.yaml')
for d in T:
 for state in ('normal','anomaly'):
  obs=d['observation_pose']; yaw=obs[5]; cam=[obs[0]+.25*math.cos(yaw),obs[1]+.25*math.sin(yaw),obs[2]]
  model=build_model(d,state).find('model'); mp=d['world_pose']; ratios=[]
  for v in model.findall('./link/visual'):
   p=list(map(float,(v.findtext('pose') or '0 0 0 0 0 0').split()));size=v.findtext('./geometry/box/size')
   if size: half=[float(x)/2 for x in size.split()]
   else:
    radius=float(v.findtext('./geometry/cylinder/radius'));half=[radius,radius,float(v.findtext('./geometry/cylinder/length'))/2]
   for sign in itertools.product((-1,1),repeat=3):
    q=rot([sign[i]*half[i] for i in range(3)],*p[3:]);q=rot([q[i]+p[i] for i in range(3)],*mp[3:]);q=[q[i]+mp[i]-cam[i] for i in range(3)];q=invrot(q,0,0,yaw);q=invrot(q,0,.4,0)
    if q[0]<=.05:ratios.append((float('inf'),float('inf')))
    else:ratios.append((abs(q[1]/q[0]),abs(q[2]/q[0])))
  h=max(x for x,y in ratios);v=max(y for x,y in ratios)
  print(d['device_id'],state,'H',round(h,2),'/',round(math.tan(.6),2),'V',round(v,2),'/',round(math.tan(.6)*720/1280,2))
  if h>math.tan(.6) or v>math.tan(.6)*720/1280: raise SystemExit('device outside conservative camera frustum')
