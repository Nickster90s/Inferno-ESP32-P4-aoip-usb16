import numpy as np, subprocess, sys, time
RATE=96000; secs=int(sys.argv[1]); dev=sys.argv[2]; d=sys.argv[3]; NCH=16
n=RATE*secs
# per-channel pseudo-random 24-bit signal at -12 dBFS-ish plus a counter in ch-independent form
rng=np.random.default_rng(1)
x=rng.integers(-(1<<21),(1<<21),size=(n,NCH),dtype=np.int32)
u=x.astype(np.uint32)&0xFFFFFF
b=np.zeros((n,NCH,3),np.uint8); b[...,0]=u&255; b[...,1]=(u>>8)&255; b[...,2]=(u>>16)&255
open(d+"/play.raw","wb").write(b.tobytes())
fmt=["-D",dev,"-f","S24_3LE","-c","16","-r",str(RATE),"-t","raw","-q"]
rec=subprocess.Popen(["arecord"]+fmt+["-d",str(secs+3),d+"/rec.raw"],stderr=subprocess.PIPE)
time.sleep(1)
pl=subprocess.run(["aplay"]+fmt+[d+"/play.raw"],stderr=subprocess.PIPE)
_,rerr=rec.communicate()
print("aplay:",pl.stderr.decode().strip()[:200],"| arecord:",rerr.decode().strip()[:200])
r=np.fromfile(d+"/rec.raw",np.uint8); r=r[:len(r)//48*48].reshape(-1,NCH,3).astype(np.int32)
v=r[...,0]|r[...,1]<<8|r[...,2]<<16; v=np.where(v>=1<<23,v-(1<<24),v)
print("captured %d frames"%len(v))
for c in range(NCH):
    y=v[:,c]; nz=np.flatnonzero(y)
    if len(nz)==0: print("ch%2d: silence"%(c+1)); continue
    # find delay: locate a 64-sample key from the middle of the played signal
    key=x[n//2:n//2+64,c]; 
    pos=-1
    first=y[nz[0]:]
    # search by matching first sample candidates
    cand=np.flatnonzero(y==key[0])
    for p in cand:
        if p+64<=len(y) and np.array_equal(y[p:p+64],key): pos=p; break
    if pos<0:
        # maybe gain/other channel: report correlation only
        which=[k for k in range(NCH) if len(np.flatnonzero(y==x[n//2,k]))]
        print("ch%2d: signal present (peak %.1f dBFS) but not bit-identical to played ch%d"%(c+1,20*np.log10(np.abs(y).max()/8388608),c+1)); continue
    off=pos-n//2                      # capture index of played frame 0
    a=max(0,-off); e=min(n,len(y)-off)
    diff=(y[off+a:off+e]!=x[a:e,c])
    print("ch%2d: bit-exact match, loop delay %d frames = %.2f ms (incl. 1 s start offset), mismatching samples %d of %d"%(c+1,off,(off-RATE)/RATE*1000,int(diff.sum()),e-a))
