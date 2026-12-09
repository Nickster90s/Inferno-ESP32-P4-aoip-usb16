"""looptest.py <secs> <alsa device> <dir> [rate] [bits]
Plays a random signal on all 16 channels and records all 16 (play.raw, rec.raw).
USB16 is always S32_LE. bits 32 (default): every bit random -- for the wire at
PCM 32, checks the low byte too. bits 24: low byte 0 -- what a PCM 24 wire carries.
(Taken from the AVB16 tree; there 24 meant S24_3LE.)"""
import numpy as np, subprocess, sys, time
secs=int(sys.argv[1]); dev=sys.argv[2]; d=sys.argv[3]; NCH=16
RATE=int(sys.argv[4]) if len(sys.argv)>4 else 96000
BITS=int(sys.argv[5]) if len(sys.argv)>5 else 32
n=RATE*secs
rng=np.random.default_rng(1)
x=rng.integers(-(1<<31),(1<<31),size=(n,NCH),dtype=np.int64).astype(np.int32)
if BITS==24: x=x & np.int32(-256)                 # PCM 24 on the wire: low byte 0
open(d+"/play.raw","wb").write(x.astype("<i4").tobytes())
fmt=["-D",dev,"-f","S32_LE","-c","16","-r",str(RATE),"-t","raw","-q"]
rec=subprocess.Popen(["arecord"]+fmt+["-d",str(secs+3),d+"/rec.raw"],stderr=subprocess.PIPE)
time.sleep(1)
pl=subprocess.run(["aplay"]+fmt+[d+"/play.raw"],stderr=subprocess.PIPE)
_,rerr=rec.communicate()
print("aplay:",pl.stderr.decode().strip()[:200],"| arecord:",rerr.decode().strip()[:200])
v=np.fromfile(d+"/rec.raw","<i4"); v=v[:len(v)//NCH*NCH].reshape(-1,NCH)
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
        print("ch%2d: signal present but not bit-identical to played ch%d"%(c+1,c+1)); continue
    off=pos-n//2                      # capture index of played frame 0
    a=max(0,-off); e=min(n,len(y)-off)
    diff=(y[off+a:off+e]!=x[a:e,c])
    print("ch%2d: bit-exact match, loop delay %d frames = %.2f ms (incl. 1 s start offset), mismatching samples %d of %d"%(c+1,off,(off-RATE)/RATE*1000,int(diff.sum()),e-a))
