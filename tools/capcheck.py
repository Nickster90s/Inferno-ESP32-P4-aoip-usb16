import numpy as np, sys
# a raw 16-channel S32_LE capture (USB16 is 32 bit); levels from the top 24 bits
v=np.fromfile(sys.argv[1],"<i4"); v=(v[:len(v)//16*16].reshape(-1,16)>>8).astype(np.int32)
print("frames",len(v),"= %.3f s"%(len(v)/96000))
if len(v)==0: sys.exit()
pk=np.abs(v).max(axis=0); print("peak dBFS per ch:", [int(round(20*np.log10(p/8388608))) if p else -999 for p in pk])
for c in range(16):
    if pk[c]>0:
        x=v[:,c]; z=(x==0).astype(np.int8); d=np.diff(np.r_[0,z,0]); st=np.flatnonzero(d==1); en=np.flatnonzero(d==-1); runs=en-st
        print("ch%d: zero samples %d, zero runs >=8 samples: %d, longest %d"%(c+1,int(z.sum()),int((runs>=8).sum()),int(runs.max()) if len(runs) else 0))
