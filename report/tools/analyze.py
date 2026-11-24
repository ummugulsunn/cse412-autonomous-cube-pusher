"""Offline evaluation of recorded missions -> figures + metrics.json (report material)."""
import glob, json, math, os, re, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import yaml

EVAL = os.path.expanduser('~/eval'); OUT = os.path.join(EVAL, 'out'); os.makedirs(OUT, exist_ok=True)
PKG = os.path.expanduser('~/cse412_ws/src/cube_pusher')
COL = {'red': '#d62728', 'green': '#2ca02c', 'blue': '#1f77b4'}
TARGETS = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}
WALLS = [(0, 2.05, 6.2, .1), (0, -2.05, 6.2, .1), (3.05, 0, .1, 4), (-3.05, 0, .1, 4),
         (-.35, -1.275, .1, 1.45), (-.35, 1.275, .1, 1.45), (.9, -1.5, .1, 1.0), (.9, 1.1, .1, 1.8)]
plt.rcParams.update({'font.size': 9, 'font.family': 'DejaVu Sans', 'axes.grid': True, 'grid.alpha': .3,
                     'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 220})


def load(p):
    R = [json.loads(l) for l in open(p) if l.strip()]
    st = [r for r in R if r['k'] == 'status' and 'MISSION START' in r['s']]
    t0 = st[0]['t'] if st else 0.0
    R = [r for r in R if r['t'] > 1.0]  # drop records before /clock arrived
    for r in R:
        r['t'] -= t0
    return R


def interp_truth(tr, name, t):
    T = np.array([r['t'] for r in tr]); P = np.array([r[name] for r in tr])
    i = np.searchsorted(T, t)
    if i <= 0 or i >= len(T):
        return None, None
    a = (t - T[i - 1]) / (T[i] - T[i - 1])
    p = P[i - 1] + a * (P[i] - P[i - 1])
    p[2] = P[i - 1][2] + a * math.atan2(math.sin(P[i][2] - P[i - 1][2]), math.cos(P[i][2] - P[i - 1][2]))
    moving = np.hypot(*(P[i][:2] - P[i - 1][:2])) / max(T[i] - T[i - 1], 1e-3)
    return p, moving


def dist_to_walls(x, y):
    d = []
    for cx, cy, w, h in WALLS:
        dx = max(abs(x - cx) - w / 2, 0); dy = max(abs(y - cy) - h / 2, 0)
        d.append(math.hypot(dx, dy))
    return min(d)


runs = sorted(glob.glob(os.path.join(EVAL, 'run*.jsonl')))
M = {'runs': []}
data = {}
for p in runs:
    name = os.path.basename(p)[:-6]; R = load(p); data[name] = R
    tr = [r for r in R if r['k'] == 'truth' and 'pusher_bot' in r]
    est = [r for r in R if r['k'] == 'est' and r['t'] >= 0]
    end = [r for r in R if r['k'] == 'status' and 'MISSION END' in r['s']]
    if not end:
        continue
    t_end = end[0]['t']
    judge = {}
    for r in R:
        if r['k'] == 'judge':
            m = re.search(r'JUDGE: (\w+) delivered at ([\d.]+)s', r['s'])
            judge[m.group(1)] = float(m.group(2))
    # localisation error
    E = []
    for r in est:
        if r['t'] > t_end + 1:
            break
        g, _ = interp_truth(tr, 'pusher_bot', r['t'])
        if g is None:
            continue
        E.append((r['t'], math.hypot(r['x'] - g[0], r['y'] - g[1]),
                  abs(math.degrees(math.atan2(math.sin(r['yaw'] - g[2]), math.cos(r['yaw'] - g[2]))))))
    E = np.array(E)
    # detection error (cube static, robot pose from truth)
    D = {c: [] for c in COL}
    for r in R:
        if r['k'] != 'det' or r['t'] < 0 or r['t'] > t_end:
            continue
        g, mv = interp_truth(tr, 'cube_' + r['c'], r['t'])
        rb, _ = interp_truth(tr, 'pusher_bot', r['t'])
        if g is None or mv > 0.01:
            continue
        D[r['c']].append((math.hypot(r['x'] - g[0], r['y'] - g[1]), math.hypot(g[0] - rb[0], g[1] - rb[1])))
    final = {c: tr[-1]['cube_' + c][:2] for c in COL} if tr else {}
    path = np.array([r['pusher_bot'][:2] for r in tr if 0 <= r['t'] <= t_end])
    navs = sum(1 for r in R if r['k'] == 'status' and 'navigating to pre-push' in r['s'] and 0 <= r['t'] <= t_end)
    fails = sum(1 for r in R if r['k'] == 'status' and 'navigation failed' in r['s'] and 0 <= r['t'] <= t_end)
    pushes = sum(1 for r in R if r['k'] == 'status' and ': pushing' in r['s'] and 0 <= r['t'] <= t_end)
    minwall = min(dist_to_walls(*q) for q in path) if len(path) else float('nan')
    M['runs'].append({
        'run': name, 'mission_time': t_end, 'judge': judge, 'delivered': len(judge),
        'final_offset': {c: [round(final[c][0] - TARGETS[c][0], 3), round(final[c][1] - TARGETS[c][1], 3)] for c in final},
        'loc_rmse_m': float(np.sqrt(np.mean(E[:, 1] ** 2))), 'loc_max_m': float(E[:, 1].max()),
        'yaw_rmse_deg': float(np.sqrt(np.mean(E[:, 2] ** 2))), 'yaw_max_deg': float(E[:, 2].max()),
        'det': {c: {'n': len(v), 'mean_m': float(np.mean([a for a, _ in v])) if v else None,
                    'p95_m': float(np.percentile([a for a, _ in v], 95)) if v else None} for c, v in D.items()},
        'path_length_m': float(np.sum(np.hypot(*np.diff(path, axis=0).T))) if len(path) > 1 else 0,
        'nav_goals': navs, 'nav_failures': fails, 'pushes': pushes,
        'min_base_to_wall_m': minwall})
    data[name + '_E'] = E; data[name + '_D'] = D; data[name + '_tr'] = tr; data[name + '_tend'] = t_end

# ---------- map accuracy
my = yaml.safe_load(open(os.path.join(PKG, 'maps', 'arena.yaml')))
img = plt.imread(os.path.join(PKG, 'maps', my['image']))
if img.dtype != np.uint8:
    img = (img * 255).astype(np.uint8) if img.max() <= 1 else img.astype(np.uint8)
res = my['resolution']; ox, oy = my['origin'][:2]; H, W = img.shape[:2]
occ = np.argwhere(img < 100)
occ_xy = np.c_[ox + (occ[:, 1] + .5) * res, oy + (H - occ[:, 0] - .5) * res]
dw = np.array([dist_to_walls(x, y) for x, y in occ_xy])
# coverage: sample the wall faces that face the arena interior
samples = []
for cx, cy, w, h in WALLS:
    for s in np.arange(-.5, .5001, .02):
        for (x, y) in [(cx + s * w, cy + h / 2), (cx + s * w, cy - h / 2), (cx + w / 2, cy + s * h), (cx - w / 2, cy + s * h)]:
            if abs(x) <= 3.0 + 1e-6 and abs(y) <= 2.0 + 1e-6:
                samples.append((x, y))
samples = np.array(samples)
from math import inf
cov = np.mean([np.min(np.hypot(occ_xy[:, 0] - x, occ_xy[:, 1] - y)) <= 0.075 for x, y in samples])
M['map'] = {'cells': [int(W), int(H)], 'resolution': res, 'occupied_cells': int(len(occ)),
            'occ_dist_mean_m': float(dw.mean()), 'occ_dist_p95_m': float(np.percentile(dw, 95)),
            'occ_within_5cm': float(np.mean(dw <= .05)), 'wall_face_coverage_7_5cm': float(cov)}

# ---------- figures
def arena(ax, show_map=True):
    if show_map:
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=[ox, ox + W * res, oy, oy + H * res], alpha=.55, zorder=0)
    for cx, cy, w, h in WALLS:
        ax.add_patch(Rectangle((cx - w / 2, cy - h / 2), w, h, fill=False, ec='#444', lw=.6, ls='--', zorder=1))
    for c, (x, y) in TARGETS.items():
        ax.add_patch(Rectangle((x - .3, y - .3), .6, .6, fc=COL[c], alpha=.15, ec=COL[c], lw=.8, zorder=1))
    ax.set_xlim(-3.15, 3.15); ax.set_ylim(-2.15, 2.15); ax.set_aspect('equal')
    ax.set_xlabel('x [m] (arena / map frame)'); ax.set_ylabel('y [m]')

best = min(M['runs'], key=lambda r: r['mission_time'])['run']
tr = data[best + '_tr']; tend = data[best + '_tend']
fig, ax = plt.subplots(figsize=(7.2, 5.0)); arena(ax)
P = np.array([r['pusher_bot'][:2] for r in tr if 0 <= r['t'] <= tend]); T = np.array([r['t'] for r in tr if 0 <= r['t'] <= tend])
sc = ax.scatter(P[:, 0], P[:, 1], c=T, cmap='viridis', s=3, zorder=3, label='robot base (ground truth)')
ax.plot(P[:, 0], P[:, 1], color='#555', lw=.4, zorder=2)
for c in COL:
    C = np.array([r['cube_' + c][:2] for r in tr if 0 <= r['t'] <= tend])
    ax.plot(C[:, 0], C[:, 1], color=COL[c], lw=2.2, zorder=4, label=f'{c} cube')
    ax.plot(*C[0], 's', color=COL[c], ms=7, mfc='white', zorder=5); ax.plot(*C[-1], 's', color=COL[c], ms=7, zorder=5)
ax.plot(-2.4, -1.4, marker='*', color='k', ms=10, zorder=6, ls='none', label='start pose')
cb = fig.colorbar(sc, ax=ax, fraction=.03, pad=.02); cb.set_label('mission time [s]')
ax.legend(loc='upper left', fontsize=7, framealpha=.9, ncol=2)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig_trajectory.png')); plt.close(fig)

fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 3.8), sharex=True)
for r in M['runs']:
    E = data[r['run'] + '_E']
    a1.plot(E[:, 0], E[:, 1] * 100, lw=.9, label=r['run'].replace('run', 'run '))
    a2.plot(E[:, 0], E[:, 2], lw=.9)
a1.set_ylabel('position error [cm]'); a2.set_ylabel('heading error [°]'); a2.set_xlabel('mission time [s]')
a1.legend(fontsize=7, ncol=len(M['runs']), loc='upper right')
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig_localisation_error.png')); plt.close(fig)

fig, ax = plt.subplots(figsize=(7.2, 2.9))
for c in COL:
    v = [x for r in M['runs'] for x in data[r['run'] + '_D'][c]]
    if v:
        v = np.array(v); ax.scatter(v[:, 1], v[:, 0] * 100, s=5, alpha=.45, color=COL[c], label=f'{c} (n={len(v)})')
ax.set_xlabel('camera-to-cube distance [m]'); ax.set_ylabel('detection error [cm]'); ax.legend(fontsize=7)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig_detection_error.png')); plt.close(fig)

fig, ax = plt.subplots(figsize=(7.2, 1.9))
for i, r in enumerate(M['runs']):
    prev = 0.0
    for c in ['green', 'red', 'blue']:
        t = r['judge'].get(c)
        if t is None:
            continue
        ax.barh(i, t - prev, left=prev, color=COL[c], alpha=.75, height=.55)
        ax.text(prev + (t - prev) / 2, i, f'{c}\n{t:.0f} s', ha='center', va='center', fontsize=6.5, color='white')
        prev = t
ax.axvline(480, color='k', lw=.8, ls='--'); ax.text(478, len(M['runs']) - .5, '8-min limit', ha='right', fontsize=7)
ax.set_yticks(range(len(M['runs']))); ax.set_yticklabels([r['run'].replace('run', 'run ') for r in M['runs']])
ax.set_xlim(0, 490); ax.set_xlabel('time since MISSION START [s] (referee, ground truth)'); ax.invert_yaxis(); ax.grid(axis='y', visible=False)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig_timeline.png')); plt.close(fig)

fig, ax = plt.subplots(figsize=(6.4, 4.4)); arena(ax)
ax.scatter(occ_xy[:, 0], occ_xy[:, 1], s=1.2, c=np.clip(dw * 100, 0, 10), cmap='plasma', zorder=3)
ax.set_title('occupied map cells (colour = distance to true wall, 0–10 cm); dashed = SDF walls', fontsize=8)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig_map_accuracy.png')); plt.close(fig)

json.dump(M, open(os.path.join(OUT, 'metrics.json'), 'w'), indent=1)
print(json.dumps(M, indent=1))
