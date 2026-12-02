import socket, struct, sys, time
SRC=sys.argv[1]; secs=float(sys.argv[2]); IFIP="169.254.125.223"
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
s.bind(("",8708)); s.setsockopt(socket.IPPROTO_IP,socket.IP_ADD_MEMBERSHIP,socket.inet_aton("224.0.0.233")+socket.inet_aton(IFIP)); s.settimeout(1)
t_end=time.time()+secs; t0=time.time(); lat_max={}; missed0=None; missed=None; n=0; hist=[]
while time.time()<t_end:
    try: d,a=s.recvfrom(4096)
    except socket.timeout: continue
    if a[0]!=SRC: continue
    n+=1; o=32
    while o+4<=len(d):
        ln,ty=struct.unpack(">HH",d[o:o+4])
        if ln<4: break
        r=d[o:o+ln]
        if ty==0x8003 and len(r)>=24:
            nf=struct.unpack(">H",r[12:14])[0]; rate=struct.unpack(">I",r[20:24])[0]
            w=struct.unpack(">%dI"%nf,r[24:24+4*nf]) if len(r)>=24+4*nf else ()
            nz={i:v for i,v in enumerate(w) if v}
            hist.append((round(time.time()-t0,1),nz))
            for i,v in nz.items(): lat_max[i]=max(lat_max.get(i,0),v)
        if ty==0x8004 and len(r)>=20:
            nf=struct.unpack(">H",r[12:14])[0]
            w=struct.unpack(">%dI"%nf,r[20:20+4*nf]) if len(r)>=20+4*nf else ()
            missed={i:v for i,v in enumerate(w) if v}
            if missed0 is None: missed0=dict(missed)
        o+=ln
print("heartbeats from",SRC,":",n)
print("max latency per rx flow slot (samples @96k; /96 = ms):",{k:(v,round(v/96,2)) for k,v in sorted(lat_max.items())})
print("missed counters start:",missed0); print("missed counters end:  ",missed)
print("samples of per-second latency:",hist[:3],"...",hist[-2:])
