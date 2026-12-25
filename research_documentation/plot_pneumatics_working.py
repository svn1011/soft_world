"""Regenerate the pressure figures from the archived 60 Hz commands."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

base = Path(__file__).resolve().parent
raw = np.loadtxt(base/'pressures_working.csv', delimiter=',', skiprows=1)
t = raw[:,0]
p = raw[:,1:].reshape(-1,4,3)
trace = np.loadtxt(base/'pneumatic_trace_working.csv.gz', delimiter=',', skiprows=1,
                   usecols=(1,3,4,5,11,12)).reshape(-1,4,6)
np.testing.assert_allclose(raw[:,1:],trace[:,:,1:4].reshape(-1,12)/1000,atol=1e-6)
np.testing.assert_allclose(t,trace[:,0,0],atol=1e-6)
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.edgecolor':'#9caabb','text.color':'#172e44','pdf.fonttype':42})
legs = ['Front left','Front right','Rear left','Rear right']
colors = ['#6150b8','#007b78','#bf4920']
fig,axes = plt.subplots(2,2,figsize=(8.4,5.1),sharex=True,sharey=True)
for i,ax in enumerate(axes.flat):
    ax.axvspan(0,3.5,color='#e1ecf5')
    ax.axvspan(3.5,5,color='#f6eddc')
    ax.set_title(legs[i],loc='left',weight='bold',fontsize=11)
    for j,c in enumerate(colors):
        ax.plot(t,p[:,i,j],color=c,lw=1.65,ls='--' if j==2 else '-',label=f'P{j+1}')
    ax.set(xlim=(0,17),ylim=(-10,250),xticks=[0,3.5,5,9,13,17],yticks=range(0,251,50))
    ax.grid(axis='y',alpha=.24)
    if i%2==0:
        ax.set_ylabel('Command (kPa)')
    if i>=2:
        ax.set_xlabel('Simulation time (s)')
fig.legend(*axes.flat[0].get_legend_handles_labels(),loc='upper center',ncol=3,frameon=False)
fig.tight_layout(rect=[0,0,1,.94])
fig.savefig(base/'chamber_commands_working.pdf',bbox_inches='tight')
fig,axes = plt.subplots(2,1,figsize=(8.4,4.65),sharex=True)
cycle=(t>=9)&(t<=13)
mx,my=trace[:,:,4],trace[:,:,5]
for ax,y,title in zip(axes,[p[:,:,1]-p[:,:,2],np.hypot(mx,my)],['P2 − P3 (kPa)','Moment (N m)']):
    for k,leg in enumerate(['Rear left','Front left','Rear right','Front right']):
        if k%2==0:
            ax.axvspan(9+k,10+k,color='#eaf2f6')
        if ax is axes[0]:
            ax.text(9.5+k,1.05,leg,transform=ax.get_xaxis_transform(),ha='center',weight='bold')
    for i,leg in enumerate(legs):
        ax.plot(t[cycle],y[cycle,i],label=leg,lw=1.7,color=['#842345','#007b78','#3858ab','#cc6c08'][i],
                ls=['-','--','-.',':'][i])
    ax.set(ylabel=title,xlim=(9,13),xticks=range(9,14))
    ax.grid(axis='y',alpha=.25)
axes[1].set_xlabel('Simulation time (s)')
fig.legend(*axes[0].get_legend_handles_labels(),loc='lower center',ncol=4,frameon=False)
fig.tight_layout(rect=[0,.08,1,1])
fig.savefig(base/'pressure_cycle_working.pdf',bbox_inches='tight')
for y in (p[:,:,1]-p[:,:,2], np.hypot(mx,my)):
    print(y[cycle].min(),y[cycle].max())
print(p[t>=5].min(0),p[t>=5].max(0))
