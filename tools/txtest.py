#!/usr/bin/python3
"""Act as an AoIP receiver: ask the board for flows, record the packets, verify them."""
import socket, struct, sys, time, subprocess, threading
import numpy as np
BOARD=sys.argv[1]; MYIP=sys.argv[2]; RATE=int(sys.argv[3]); NFLOWS=int(sys.argv[4]); FPP=int(sys.argv[5]); SECS=float(sys.argv[6]); DEV=sys.argv[7]; SCR=sys.argv[8]
IF=b'enxc8a362edce63'; NCH=8
def request(sock, seq, chans, fpp, port, name=b"txtest"):
    host=b"txtest-pc"; nch=len(chans); so=0x26+nch*2+10
    strings=host+b"\0"; fn_off=len(strings)+so; strings+=name+b"\0"
    while (len(strings)+so)%8: strings+=b"\0"
    blob_off=len(strings)+so
    strings+=struct.pack(">HH",0x0802,port)+socket.inet_aton(MYIP)
    b=struct.pack(">HIIHHH",so,RATE,24,1,nch,blob_off)+b"".join(struct.pack(">H",c) for c in chans)
    b+=struct.pack(">HHHHH",0x1c+2*nch,0x0a00,2,fpp,fn_off)+bytes(12)
    assert len(b)==so-10
    body=b+strings
    pkt=struct.pack(">HHHHH",0x1102,10+len(body),seq,0x0100,0)+body
    sock.sendto(pkt,(BOARD,4455)); r=sock.recv(200)
    return struct.unpack(">H",r[8:10])[0], r[10:16]
ctl=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); ctl.setsockopt(socket.SOL_SOCKET,socket.SO_BINDTODEVICE,IF); ctl.settimeout(2)
socks=[]; handles=[]
for i in range(NFLOWS):
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,8<<20)
    s.bind((MYIP,15000+i)); s.settimeout(0.5); socks.append(s)
for i in range(NFLOWS):
    code,h=request(ctl,10+i,[i*8+k+1 for k in range(NCH)],FPP,15000+i); handles.append(h)
    print("flow",i,"reply code 0x%04x handle %s"%(code,h.hex()))
# play the counter pattern
n=int(RATE*(SECS+3))
idx=(np.arange(n,dtype=np.uint32)[:,None]*16+np.arange(16,dtype=np.uint32)[None,:]+16)&0xFFFFFF
b=np.zeros((n,16,3),np.uint8); b[...,0]=idx&255; b[...,1]=(idx>>8)&255; b[...,2]=(idx>>16)&255
open(SCR+"/play.raw","wb").write(b.tobytes())
pl=subprocess.Popen(["aplay","-D",DEV,"-f","S24_3LE","-c","16","-r",str(RATE),"-t","raw","-q",SCR+"/play.raw"],stderr=subprocess.PIPE)
res=[None]*NFLOWS
def rx(i):
    s=socks[i]; pk=[]; t_end=time.time()+SECS+1.5; last_ka=0; src=None
    while time.time()<t_end:
        try: d,a=s.recvfrom(2048)
        except socket.timeout: continue
        pk.append((time.monotonic(),d)); src=a
        if time.time()-last_ka>0.2: s.sendto(b"\x13\x37",a); last_ka=time.time()
    res[i]=(pk,src)
th=[threading.Thread(target=rx,args=(i,)) for i in range(NFLOWS)]
[t.start() for t in th]; [t.join() for t in th]
pl.terminate()
# stop flows
for i,h in enumerate(handles):
    ctl.sendto(struct.pack(">HHHHH",0x1102,16,50+i,0x0101,0)+h,(BOARD,4455))
    try: ctl.recv(100)
    except Exception: pass
for i in range(NFLOWS):
    pk,src=res[i]
    if not pk: print("flow",i,"NO PACKETS"); continue
    L=len(pk[0][1]); good=[p for p in pk if len(p[1])==L and p[1][0]==2]
    arr=np.frombuffer(b"".join(p[1] for p in good),np.uint8).reshape(-1,L)
    sec=arr[:,1:5].astype(np.uint64); sec=(sec[:,0]<<24|sec[:,1]<<16|sec[:,2]<<8|sec[:,3])
    sub=arr[:,5:9].astype(np.uint64); sub=(sub[:,0]<<24|sub[:,1]<<16|sub[:,2]<<8|sub[:,3])
    ts=(sec*RATE+sub).astype(np.int64); d=np.diff(ts)
    t=np.array([p[0] for p in good]); dur=t[-1]-t[0]
    print("flow %d from %s: %d packets, len %d, %.0f pps over %.1f s; ts step != fpp: %d (max gap %d frames)"%(i,src,len(good),L,len(good)/dur,dur,int((d!=FPP).sum()),int(d.max())))
    ia=np.diff(t)*1e6; print("   inter-arrival us: median %.0f  p99 %.0f  max %.0f"%(np.median(ia),np.percentile(ia,99),ia.max()))
    smp=arr[:,9:].reshape(len(good),FPP,NCH,3).astype(np.uint32); v=(smp[...,0]<<16|smp[...,1]<<8|smp[...,2]).reshape(-1,NCH)
    nz=np.flatnonzero(v[:,0])
    if len(nz)==0: print("   payload all zero"); continue
    w=v[nz[0]:nz[-1]+1]
    exp=(w[:,0:1]+np.arange(NCH,dtype=np.uint32))&0xFFFFFF
    chan_ok=(w==exp).all(axis=1)
    f=(w[:,0].astype(np.int64)-16-i*8)//16; df=np.diff(f)
    wrap=(df==1-(1<<20))
    bad=np.flatnonzero((df!=1)&~wrap)
    if len(bad): print("   discontinuities at seconds into the audio:", sorted(set(np.round(bad/RATE,2).tolist()))[:12], "of", round(len(w)/RATE,2))
    print("   audio frames %d, first ch value ok (slot0 = tx ch %d): %s, channel misalignment %d, discontinuities %d (zero frames inside %d)"%(len(w),i*8+1,bool(((w[:,0]-16-i*8)%16==0).all()),int((~chan_ok).sum()),int(((df!=1)&~wrap).sum()),int((w[:,0]==0).sum())))
