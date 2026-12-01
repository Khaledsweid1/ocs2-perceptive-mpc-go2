import numpy as np, sys, os
f=sys.argv[1] if len(sys.argv)>1 else "/tmp/eth_go2_traj.csv"
if not os.path.exists(f): print("no csv"); raise SystemExit(1)
L=[l.strip() for l in open(f) if l.strip()]
hdr=L[0].split(","); D=np.array([[float(x) for x in l.split(",")] for l in L[1:]])
if len(D)<20: print("too few samples: %d"%len(D)); raise SystemExit(1)
c={h:i for i,h in enumerate(hdr)}
t=D[:,c["time"]]; mode=D[:,c["mode"]].astype(int)
px,py,pz=D[:,c["px"]],D[:,c["py"]],D[:,c["pz"]]
roll,pitch=D[:,c["roll"]],D[:,c["pitch"]]
nc=np.array([bin(m & 15).count("1") for m in mode])
up=pz>0.15
print("  samples %d   sim time %.2f -> %.2f s" % (len(D), t[0], t[-1]))
print("  upright until t=%.1f s  (x=%+.3f m)" % (t[up][-1], px[up][-1]))
w=up & (t>t[0]+4)
if w.sum()<20: print("  too little walking data"); raise SystemExit
v=np.gradient(px[w], t[w])
print("  WALKING PHASE:")
print("    distance      %+.3f m in %.1f s" % (px[w][-1]-px[w][0], t[w][-1]-t[w][0]))
print("    speed         mean %+.3f m/s   p50 %+.3f   (commanded %s)" % (v.mean(), np.median(v), os.environ.get("VX","0.3")))
print("    lateral |y|   max %.3f m" % np.abs(py[w]-py[w][0]).max())
print("    base z        %.3f +- %.3f m" % (pz[w].mean(), pz[w].std()))
print("    |roll|,|pitch| max %.1f, %.1f deg" % (np.degrees(np.abs(roll[w])).max(), np.degrees(np.abs(pitch[w])).max()))
print("    stance count  mean %.2f  (trot -> 2.0)" % nc[w].mean())
u,ct=np.unique(mode[w],return_counts=True)
print("    modes seen    %s" % ", ".join("%d:%.0f%%"%(m,100*k/w.sum()) for m,k in zip(u,ct)))
