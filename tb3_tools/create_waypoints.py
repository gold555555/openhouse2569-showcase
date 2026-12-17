from pathlib import Path
import json,hashlib,math,shutil,datetime
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt,label
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path('/home/robot');mp=root/'maps/open_house_manual.yaml';meta=yaml.safe_load(mp.read_text());pgm=mp.parent/meta['image'];grid=np.array(Image.open(pgm));res=meta['resolution'];ox,oy,_=meta['origin'];h,w=grid.shape
free=grid==254
# Include unknown space and the map boundary as blocked when computing clearance.
clear=distance_transform_edt(np.pad(free,1,constant_values=False))[1:-1,1:-1]*res
labels,count=label(free & (clear>=.30))
points=[('A',24,32),('B',44,30),('C',35,51)]
result={'schema_version':1,'frame_id':'map','map_yaml':str(mp),'map_yaml_sha256':hashlib.sha256(mp.read_bytes()).hexdigest(),'map_image_sha256':hashlib.sha256(pgm.read_bytes()).hexdigest(),'resolution_m':res,'navigation_verified':False,'waypoints':{}}
components=[]
for name,c,r in points:
 assert free[r,c] and clear[r,c]>=.30,(name,clear[r,c])
 components.append(int(labels[r,c]))
 x=ox+(c+.5)*res;y=oy+(h-r-.5)*res
 result['waypoints'][name]={'position':{'x':round(x,3),'y':round(y,3),'z':0.0},'orientation':{'x':0.0,'y':0.0,'z':0.0,'w':1.0},'yaw_rad':0.0,'clearance_to_nonfree_m':round(float(clear[r,c]),3)}
assert len(set(components))==1 and components[0]!=0,'No common 30cm-clearance connected free region'
for ext in ['json','yaml']:
 p=mp.parent/f'open_house_waypoints.{ext}'
 if p.exists():shutil.copy2(p,str(p)+'.bak-'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
 p.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n' if ext=='json' else yaml.safe_dump(result,sort_keys=False,allow_unicode=True))
fig,ax=plt.subplots(figsize=(7,7));ax.imshow(grid,cmap='gray',vmin=0,vmax=254,origin='upper',extent=[ox,ox+w*res,oy,oy+h*res],interpolation='nearest')
for name,p in result['waypoints'].items():
 x=p['position']['x'];y=p['position']['y'];ax.add_patch(plt.Circle((x,y),.30,fill=False,color='#147d92',linestyle='--',linewidth=1.4));ax.scatter(x,y,s=120,color='#d73532',edgecolor='white',zorder=4);ax.annotate(f'{name} ({x:.3f}, {y:.3f})',(x,y),xytext=(0,15),textcoords='offset points',ha='center',weight='bold',fontsize=10,color='#9c1616');ax.arrow(x,y,.16,0,width=.012,color='#d73532',length_includes_head=True)
ax.set(xlabel='map x (m)',ylabel='map y (m)',title='Open House: A / B / C\nDashed circles: 0.30 m clearance region');ax.set_aspect('equal');ax.grid(alpha=.18);fig.tight_layout();fig.savefig(mp.parent/'open_house_waypoints.png',dpi=160);plt.close(fig)
print(json.dumps(result,indent=2));print('PASS: all points free, clearance >= 0.30m, same connected safe region')
