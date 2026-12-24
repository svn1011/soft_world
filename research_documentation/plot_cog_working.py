"""Plot measured horizontal COG motion over complete four-second walking cycles."""
import argparse
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(source, output, trial):
    data = np.genfromtxt(source, names=True, delimiter=',')
    data = data[data['trial']==trial]
    t = data['time_s']
    cycles = int((t[-1]-5+1e-7)/4) if len(t) else 0
    if cycles < 1:
        raise ValueError("Record at least 9 seconds of walking simulation in this trial")
    keep = (t>=5) & (t<=5+4*cycles)
    t = t[keep]-5
    xy = np.column_stack((data['cog_x_mm'],data['cog_y_mm']))[keep]
    xy -= xy[0]
    sway = xy - (t/t[-1])[:,None]*xy[-1]
    fig, axes = plt.subplots(1,2,figsize=(10,4.6),gridspec_kw={"width_ratios":[2.3,1]},constrained_layout=True)
    for ax, points, title in zip(axes,[xy,sway],["Ground path from walking onset","After mean drift removal"]):
        for i in range(cycles):
            seg = points[(t>=4*i)&(t<=4*(i+1))]
            ax.plot(*seg.T,color=['#872043','#008579','#3858ab'][i%3],lw=1.7,label=f'Cycle {i+1}')
        ax.scatter(*points[0],s=55,color='#172733',marker='o',zorder=4)
        ax.set(aspect='equal',xlabel='Forward (mm)',title=title)
        ax.grid(alpha=.2)
        ax.spines[['top','right']].set_visible(False)
    axes[0].set_ylabel('Lateral (mm)')
    if cycles<=6:
        axes[0].legend(ncol=3,loc='upper center',bbox_to_anchor=(.5,-.18),frameon=False)
    for ext in ('.png','.pdf'):
        fig.savefig(str(output)+ext,dpi=180)
    plt.close(fig)
    print('Net XY (mm)',xy[-1], 'Detrended peak-to-peak (mm)', np.ptp(sway,axis=0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    base = Path(__file__).parent
    parser.add_argument('source',nargs='?',type=Path,default=base/'pneumatic_cog_working.csv')
    parser.add_argument('output',nargs='?',type=Path,default=None)
    parser.add_argument('--trial',type=int,default=1)
    args = parser.parse_args()
    plot(args.source,args.output or args.source.with_name(args.source.stem+'_path_working'),args.trial)
