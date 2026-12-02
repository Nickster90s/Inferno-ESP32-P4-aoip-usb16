#!/usr/bin/python3
"""Compare play.raw / rec.raw from looptest.py, in 5 s blocks (constant memory).
   loopan.py <dir> <secs> [channels, default all 16]
Reports per checked channel the events (time s, slip in frames, samples until back in sync)."""
import numpy as np, sys
RATE=96000; NCH=16; d=sys.argv[1]; secs=int(sys.argv[2]); n=RATE*secs
chans=[int(c)-1 for c in sys.argv[3].split(",")] if len(sys.argv)>3 else list(range(NCH))
P=np.memmap(d+"/play.raw",np.uint8,"r"); R=np.memmap(d+"/rec.raw",np.uint8,"r")
P=P[:len(P)//48*48].reshape(-1,NCH,3); R=R[:len(R)//48*48].reshape(-1,NCH,3)
n=min(n,len(P))
def seg(M,c,a,b):
    a=max(a,0); b=min(b,len(M))
    if b<=a: return np.zeros(0,np.int32)
    r=M[a:b,c,:].astype(np.int32); v=r[:,0]|r[:,1]<<8|r[:,2]<<16
    return np.where(v>=1<<23,v-(1<<24),v)
def find(c,k0,guess,span):
    """offset o such that rec[o+k0 .. +48] == play[k0 .. +48], searched around guess"""
    key=seg(P,c,k0,k0+48)
    if len(key)<48: return None
    lo=guess+k0-span; y=seg(R,c,lo,guess+k0+span+48)
    for p in np.flatnonzero(y==key[0]):
        if p+48<=len(y) and np.array_equal(y[p:p+48],key): return max(lo,0)+p-k0
    return None
tot_ev=0; tot_bad=0; slips=set(); first=None
for c in chans:
    off=find(c,RATE//2,RATE,RATE)          # start offset: within 1 s of the 1 s head start
    if off is None: print("ch%d: NO MATCH"%(c+1)); continue
    if first is None: first=off
    cur=RATE//2; ev=[]; bad=0; BL=5*RATE
    while cur<n-RATE//10:
        e=min(n,cur+BL); a=seg(R,c,off+cur,off+e); b=seg(P,c,cur,cur+len(a))
        if len(a)==0: break
        m=np.flatnonzero(a!=b)
        if len(m)==0: cur+=len(a); continue
        f=cur+int(m[0]); newoff=None
        for k2 in range(f+32,min(f+RATE,n-64),32):
            newoff=find(c,k2,off,2000)
            if newoff is not None: break
        if newoff is None: ev.append((round(f/RATE,2),None,None)); break
        ev.append((round(f/RATE,2),int(newoff-off),k2-f)); bad+=k2-f
        if newoff!=off: slips.add((round(f/RATE,2),int(newoff-off)))
        off=newoff; cur=k2
    tot_ev+=len(ev); tot_bad+=bad
    if ev: print("ch%d: %d events, ~%d bad samples: %s"%(c+1,len(ev),bad,ev[:8]))
print("%d channel(s) x %d s: %d dropout events, ~%d bad samples of %d; slips (time s, frames): %s; start offset %s"%(len(chans),secs,tot_ev,tot_bad,n*len(chans),sorted(slips),first))
