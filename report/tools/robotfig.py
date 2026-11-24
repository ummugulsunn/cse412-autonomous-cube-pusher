import math, os, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, Circle, Wedge, FancyArrowPatch
plt.rcParams.update({'font.size': 8, 'font.family': 'DejaVu Sans', 'savefig.dpi': 240})
fig, ax = plt.subplots(figsize=(6.6, 3.6))
ax.add_patch(Rectangle((-.20, -.15), .40, .30, fc='#e9d8a6', ec='#7a6a3a', lw=1, label='chassis 0.40 × 0.30 × 0.20 m'))
for s in (1, -1):
    ax.add_patch(Rectangle((-.05, s * .15 - .02), .10, .04, fc='#333', ec='k'))
ax.add_patch(Circle((-.15, 0), .025, fc='#999', ec='k'))
# pusher: plate + lips
ax.add_patch(Rectangle((.23 - .015, -.15), .03, .30, fc='#7f7f7f', ec='k'))
for s in (1, -1):
    x0, y0 = .245, s * .15; L = .14; a = .30
    x1, y1 = x0 + L * math.cos(a), y0 + s * L * math.sin(a)
    ax.plot([x0, x1], [y0, y1], color='#7f7f7f', lw=4, solid_capstyle='butt')
# held cube
ax.add_patch(Rectangle((.335 - .09, -.09), .18, .18, fc='#2ca02c', alpha=.35, ec='#2ca02c', ls='--'))
ax.text(.335, 0, 'cube\n0.18 m', ha='center', va='center', fontsize=7, color='#1b5e20')
# footprint polygon (Nav2)
fp = [(-.21, .16), (.20, .16), (.38, .17), (.25, .11), (.25, -.11), (.38, -.17), (.20, -.16), (-.21, -.16)]
ax.add_patch(Polygon(fp, closed=True, fill=False, ec='#8e44ad', lw=1.2, ls='-.'))
# sensors
ax.add_patch(Circle((0, 0), .035, fc='#1f77b4', ec='k')); ax.text(0, -.055, 'LiDAR\n(z = 0.25 m)', ha='center', va='top', fontsize=6.5)
ax.add_patch(Wedge((.20, 0), .55, -40, 40, fc='#ff7f0e', alpha=.06, ec='#ff7f0e', lw=.6, zorder=0))
ax.add_patch(Rectangle((.185, -.02), .03, .04, fc='#ff7f0e', ec='k'))
ax.text(.62, .30, 'camera FOV 80°\n(pitch 0.5 rad down)', fontsize=6.5, color='#b35900')
ax.plot(0, 0, 'k+', ms=8)
ax.annotate('', xy=(.12, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='r'))
ax.annotate('', xy=(0, .12), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='g'))
ax.text(.125, .01, 'x', color='r'); ax.text(.01, .125, 'y', color='g')
ax.text(-.02, .21, 'base_footprint = wheel axle centre', fontsize=6.5)
# dimensions
def dim(p, q, t, off=(0, 0)):
    ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle='<->', lw=.7))
    ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], t, ha='center', va='center', fontsize=6.5, backgroundcolor='white')
dim((-.20, -.25), (.20, -.25), '0.40 m'); dim((-.29, -.15), (-.29, .15), '0.30 m', (-.035, 0))
dim((0, -.33), (.23, -.33), 'plate 0.23 m'); dim((0, -.41), (.335, -.41), 'hold offset 0.335 m')
ax.plot([], [], color='#333', lw=4, label='drive wheels Ø0.10 m, track 0.30 m; rear caster')
ax.plot([], [], color='#8e44ad', ls='-.', label='Nav2 footprint (8 vertices)')
ax.plot([], [], color='#7f7f7f', lw=4, label='fixed funnel pusher (lips 17°)')
ax.legend(loc='upper left', fontsize=6.5, frameon=False, bbox_to_anchor=(-.02, 1.02))
ax.set_xlim(-.36, .95); ax.set_ylim(-.46, .42); ax.set_aspect('equal'); ax.axis('off')
fig.tight_layout(); fig.savefig(os.path.expanduser('~/eval/out/fig_robot_top.png'))
