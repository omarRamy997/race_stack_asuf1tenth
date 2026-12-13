import numpy as np, sys
P = np.load(sys.argv[1]); g = P['gt']; dh = np.diff(g[:, 2]); dr = np.diff(g[:, 0])
d = np.hypot(np.diff(g[:, 3]), np.diff(g[:, 4]))
print(f'GT msgs {len(g)} over {g[-1,0]-g[0,0]:.0f} s ({len(g)/(g[-1,0]-g[0,0]):.1f} Hz), distance driven {d[d<1].sum():.0f} m')
print(f'bridge stamp gaps >0.2 s: {(dh>0.2).sum()} (max {dh.max()*1000:.0f} ms), receive gaps >0.2 s: {(dr>0.2).sum()}, p99 stamp gap {np.percentile(dh,99)*1000:.0f} ms, VM freezes {len(P["freeze"])}')
for k in ('scan', 'odom'):
    x = P[k]; print(f'{k}: {len(x)} msgs, receive gaps >0.2 s: {(np.diff(x[:,0])>0.2).sum()}')
