"""Rebuild the walking report figures from recorded CSVs and the planner."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "scripts"))
import torque_gait_working as gait

ink, teal, red, gold = "#172E44", "#087F79", "#872C45", "#B25A10"
plt.rcParams.update({"font.size":9, "text.color":ink, "axes.labelcolor":ink,
                     "axes.spines.top":False,"axes.spines.right":False,
                     "axes.edgecolor":"#a7b7c0","xtick.color":ink,"ytick.color":ink,
                     "axes.titleweight":"bold","axes.titlelocation":"left","pdf.fonttype":42})
def save(fig,name):
    fig.savefig(HERE / (name+"_working.pdf"),bbox_inches="tight",pad_inches=.05)
    plt.close(fig)

def read(name,T):
    a=np.genfromtxt(HERE/(name+"_walk_trial_working.csv"),delimiter=",",names=True)
    assert np.allclose(np.diff(a['time_s']),.25)
    b=a[a['time_s']>=5]
    assert len(b)==48*T+1
    mid=b[2*T::4*T]
    legs=['FL','FR','RL','RR']
    loads=np.array([mid[l+'_load_N'] for l in legs])
    order=np.tile([2,0,3,1],3)
    assert np.array_equal(order,mid['swing'])
    assert np.all(loads[order,np.arange(12)]==0)
    assert np.all(np.sort(loads,axis=0)[1]>0)
    dx=b['trunk_x_mm'][-1]-b['trunk_x_mm'][0]
    print(name,'distance, speed, drift, cycle increments, minimum support load',
          dx,dx/(12*T),b['trunk_y_mm'][-1]-b['trunk_y_mm'][0],np.diff(b['trunk_x_mm'][::16*T]),
          np.sort(loads,axis=0)[1].min())
    return b

fast=read('fast',1)
slow=read('continuous',3)
fig,ax=plt.subplots(1,2,figsize=(7.1,2.65),layout="constrained")
for a in ax:
    a.set_aspect('equal')
    a.grid(color='#e0eaed',lw=.55)
    a.set_axisbelow(True)
a=ax[0]
a.set_title("A   Standing geometry")
for side in (-1,1):
    for x in (-137.5,137.5):
        a.plot([x,x],[0,side*174.77],lw=3,color=teal)
        a.scatter(x,side*174.77,s=50,color=red,zorder=3)
        a.text(x,side*211,('F' if x>0 else 'R')+('L' if side>0 else 'R'),ha='center',va='center')
a.plot([-137.5,137.5],[0,0],lw=6,color=ink)
a.set(xlim=(-235,235),ylim=(-244,244),xlabel="Forward x (mm)",ylabel="Left y (mm)")
a=ax[1]
a.set_title("B   One leg in its bend plane")
for t,label,col in [(5,'Stand',ink),(9.5,'Rear-left swing',teal)]:
    q,theta,_=gait.commands(t)
    angles=np.r_[0,q[2].cumsum()]
    v=np.c_[np.cos(angles),np.sin(angles)]
    points=np.vstack(([0,0],np.cumsum((v[1:]+v[:-1])*12.5,axis=0)))
    a.plot(*points.T,'o-',ms=3.7,color=col,label=label)
a.set(xlim=(-10,220),ylim=(204,-10),xlabel="Outward reach (mm)",ylabel="Depth in plane (mm)")
a.legend(loc='lower left',fontsize=8,frameon=False)
save(fig,'geometry')

fig,axes=plt.subplots(3,1,figsize=(7,3.9),sharex=True,layout="constrained")
t=np.linspace(0,4,801)
axes[0].plot(t,8*t+8*np.sin(np.pi*t),color=ink,label='Forward')
axes[0].plot(t,-26*np.sin(np.pi*t/2),color=teal,label='Lateral')
axes[0].legend(ncol=2,loc='lower right',frameon=False,fontsize=8)
axes[0].set_ylabel('Trunk (mm)')
for k,(leg,col) in enumerate(zip(['RL','FL','RR','FR'],[teal,red,ink,gold])):
    u=np.clip(t-k,0,1)
    axes[1].plot(t,18*(4*u*(1-u))**3,color=col,lw=2)
    axes[1].text(k+.5,20,leg,ha='center',color=col,weight='bold')
axes[1].set(ylim=(-1,26),ylabel='Lift (mm)')
q=np.array([gait.commands(9+s)[0][2] for s in t])
for i,col in [(0,red),(5,ink),(10,teal)]:
    axes[2].plot(t,np.rad2deg(q[:,i]),color=col,label='Hinge '+str(i+1))
axes[2].legend(loc='upper right',ncol=3,fontsize=7,frameon=False)
axes[2].set(xlabel='Time within a steady cycle (s)',ylabel='RL bend (deg)',ylim=(-4,18))
for a in axes:
    a.set(xlim=(0,4),xticks=np.arange(5))
    a.grid(color='#dce6e9',lw=.65)
save(fig,'gait_plan')

fig,axes=plt.subplots(2,1,figsize=(7,3.7),layout='constrained')
for b,c,label in [(slow,ink,'3 s per step'),(fast,teal,'1 s per step')]:
    x=b['time_s']-5
    axes[0].plot(x,b['trunk_x_mm']-b['trunk_x_mm'][0],color=c,label=label,lw=1.7)
axes[0].set(xlim=(0,36),xticks=range(0,37,4),ylabel='Forward (mm)',xlabel='Time since walking began (s)')
axes[0].legend(loc='lower right',frameon=False)
axes[1].plot(fast['time_s']-5,fast['trunk_y_mm'],'.-',color=red)
axes[1].set(xlim=(0,12),xticks=range(13),ylabel='Lateral (mm)',xlabel='Time since walking began at 1 s per step (s)')
for a in axes:a.grid(color='#dce6e9',lw=.6)
save(fig,'trunk_motion')

fig,axes=plt.subplots(4,1,figsize=(7,4),sharex=True,layout='constrained')
for i,(a,l) in enumerate(zip(axes,['RL','FL','RR','FR'])):
    for k in range(i,12,4):a.axvspan(k,k+1,color='#DAEFED')
    a.plot(fast['time_s']-5,fast[l+'_load_N'],'o-',ms=2.6,lw=1.25,color=ink)
    a.set(ylabel=l+' (N)',yticks=[0,3,6],ylim=(-.4,6.5),xlim=(0,12),xticks=range(13))
    a.grid(axis='y',color='#dce6e9',lw=.6)
axes[-1].set_xlabel('Time since walking began (s)')
save(fig,'foot_loads')
