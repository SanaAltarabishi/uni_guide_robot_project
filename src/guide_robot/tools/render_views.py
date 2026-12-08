#!/usr/bin/env python3
"""Quick side / top schematic straight from the URDF (no RViz needed)."""
import sys, math
import xml.etree.ElementTree as ET
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
from matplotlib.lines import Line2D

def R(r,p,y):
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return [[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
def mul(A,B): return [[sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def ap(M,v): return [sum(M[i][k]*v[k] for k in range(3)) for i in range(3)]

path=sys.argv[1] if len(sys.argv)>1 else '/tmp/robot.urdf'
out=sys.argv[2] if len(sys.argv)>2 else 'robot_views.png'
root=ET.parse(path).getroot()
joints=[]
for j in root.findall('joint'):
    o=j.find('origin')
    xyz=[float(v) for v in (o.get('xyz') or '0 0 0').split()] if o is not None else [0,0,0]
    rpy=[float(v) for v in (o.get('rpy') or '0 0 0').split()] if o is not None else [0,0,0]
    joints.append((j.find('parent').get('link'),j.find('child').get('link'),xyz,rpy))
kids={c for _,c,_,_ in joints}
base=next(l.get('name') for l in root.findall('link') if l.get('name') not in kids)
P={base:([0,0,0],[[1,0,0],[0,1,0],[0,0,1]])}
ch=True
while ch:
    ch=False
    for par,c,xyz,rpy in joints:
        if par in P and c not in P:
            po,pR=P[par]; P[c]=([po[i]+ap(pR,xyz)[i] for i in range(3)],mul(pR,R(*rpy))); ch=True

parts=[]
COL={'base_link':'#a8544a','torso_link':'#e8e2d6','head_link':'#a8544a','neck_link':'#9a9a9a',
     'battery_link':'#2f6f4f','left_wheel_link':'#2b2b2b','right_wheel_link':'#2b2b2b'}
for l in root.findall('link'):
    n=l.get('name')
    if n not in P: continue
    vis=l.find('visual')
    if vis is None: continue
    g=vis.find('geometry'); o=vis.find('origin')
    xyz=[float(v) for v in (o.get('xyz') or '0 0 0').split()] if o is not None else [0,0,0]
    cw=[P[n][0][i]+ap(P[n][1],xyz)[i] for i in range(3)]
    if g.find('box') is not None:
        parts.append(('box',cw,[float(v) for v in g.find('box').get('size').split()],n))
    elif g.find('cylinder') is not None:
        c=g.find('cylinder'); parts.append(('cyl',cw,[float(c.get('radius')),float(c.get('length'))],n))
    elif g.find('sphere') is not None:
        parts.append(('sph',cw,[float(g.find('sphere').get('radius'))],n))

S=[('lidar_low_link','2D LiDAR low   -> /scan  (SLAM + nav)','#0a7'),
   ('camera_rear_link','REAR RGB-D  -> person detection','#c11'),
   ('camera_front_link','front RGB-D (nav / tablet)','#16c'),
   ('sonar_front_center_link','ultrasonic x3 front (glass, low obs.)','#a60'),
   ('sonar_rear_link','ultrasonic rear','#a60'),
   ('cliff_front_left_link','cliff / drop-off x4  (stairs!)','#b0b'),
   ('charge_port_link','charging pads + handshake pin','#111'),
   ('battery_link','battery pack (own link, movable)','#2f6f4f')]

fig,axs=plt.subplots(1,2,figsize=(15.5,6.3))
ax=axs[0]
for kind,c,s,n in parts:
    col=COL.get(n,'#555')
    if kind=='box': ax.add_patch(Rectangle((c[0]-s[0]/2,c[2]-s[2]/2),s[0],s[2],fc=col,ec='k',lw=.6))
    elif kind=='cyl':
        if 'wheel' in n: ax.add_patch(Circle((c[0],c[2]),s[0],fc=col,ec='k',lw=.8,zorder=2))
        else: ax.add_patch(Rectangle((c[0]-s[0],c[2]-s[1]/2),2*s[0],s[1],fc=col,ec='k',lw=.6))
    else: ax.add_patch(Circle((c[0],c[2]),s[0],fc=col,ec='k',lw=.6))
ax.axhline(0,color='#888',lw=1.0,zorder=0)
OFF={'charge_port_link':(-0.045,0.075)}   # display nudge only, so 6 and 8 stay readable
for i,(n,lab,col) in enumerate(S):
    if n in P:
        x,z=P[n][0][0],P[n][0][2]
        dx,dz=OFF.get(n,(0,0))
        if (dx,dz)!=(0,0):
            ax.annotate('',xy=(x,z),xytext=(x+dx,z+dz),arrowprops=dict(arrowstyle='-',lw=.6,color=col))
        ax.plot([x+dx],[z+dz],'o',ms=7,color=col,zorder=5)
        ax.text(x+dx,z+dz,str(i+1),color='w',fontsize=6,ha='center',va='center',zorder=6,weight='bold')
ax.plot([0],[0],'x',color='k',ms=9,mew=2)
ax.annotate('CoM\nz=0.39 m',(0,0),textcoords='data',xytext=(-0.385,0.60),fontsize=8,ha='left',
            arrowprops=dict(arrowstyle='-',lw=.7,color='k',shrinkA=2,shrinkB=6))
ax.annotate('',xy=(0.235,0),xytext=(0.195,0),arrowprops=dict(arrowstyle='<->',lw=1.2,color='#b0b'))
ax.text(0.24,-0.05,'4 cm look-ahead',fontsize=7,color='#b0b')
ax.set_xlim(-0.40,0.42); ax.set_ylim(-0.10,1.42); ax.set_aspect('equal')
ax.set_title('side view (X-Z)   total height 1.29 m',fontsize=10)
ax.set_xlabel('x [m]  (forward)'); ax.set_ylabel('z [m]'); ax.grid(alpha=.22)
ax.legend([Line2D([],[],marker='o',ls='',color=c,ms=7) for _,_,c in S[:len(S)]],
          [f'{i+1}. {lab}' for i,(_,lab,_) in enumerate(S)],
          loc='upper left',bbox_to_anchor=(-0.02,-0.13),fontsize=7.4,frameon=False,ncol=2,handletextpad=.3,columnspacing=1.0)

ax=axs[1]
for n,alpha in [('base_link',1.0),('torso_link',0.55)]:
    for kind,c,s,nm in parts:
        if nm==n and kind=='box':
            ax.add_patch(Rectangle((c[0]-s[0]/2,c[1]-s[1]/2),s[0],s[1],fc=COL[n],ec='k',lw=1.0,alpha=alpha))
for kind,c,s,n in parts:
    if 'wheel' in n:
        ax.add_patch(Rectangle((c[0]-0.075,c[1]-0.0175),0.15,0.035,fc='#2b2b2b',ec='k',lw=.8,zorder=3))
    if 'caster' in n:
        ax.add_patch(Circle((c[0],c[1]),0.035,fc='#9a9a9a',ec='k',lw=.6,zorder=3))
hull=[(-0.195,0.0),(-0.020,-0.232),(0.195,-0.140),(0.195,0.140),(-0.020,0.232)]
ax.add_patch(Polygon(hull,closed=True,fc='none',ec='#2a7',lw=1.8,ls='--',zorder=4))
ax.plot([0],[0],'x',color='k',ms=10,mew=2,zorder=6)
for i,(n,lab,col) in enumerate(S):
    if n in P:
        ax.plot([P[n][0][0]],[P[n][0][1]],'o',ms=6,color=col,zorder=7)
ax.annotate('front',(0.40,-0.02),ha='right',fontsize=9,color='#333')
ax.annotate('rear',(-0.38,-0.02),ha='left',fontsize=9,color='#333')
ax.annotate('support polygon\n(stability margin 15 cm)',(0.30,-0.27),fontsize=7.5,color='#2a7')
ax.set_xlim(-0.40,0.44); ax.set_ylim(-0.33,0.33); ax.set_aspect('equal')
ax.set_title('top view (X-Y)   wheels, footprint, support polygon',fontsize=10)
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.grid(alpha=.22)
fig.suptitle('guide_robot  —  generated from  urdf/guide_robot.urdf.xacro  (every dimension is a parameter)',fontsize=11)
fig.tight_layout(rect=[0,0.16,1,0.95])
fig.savefig(out,dpi=160)
print('saved',out)
