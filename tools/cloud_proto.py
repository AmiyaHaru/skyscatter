import numpy as np, time, sys
from PIL import Image
from scipy.ndimage import map_coordinates
src=open('/tmp/claude-0/-home-claude/23ddc90c-95a6-5dcc-ab74-4737a5fb4e50/scratchpad/preview.py').read().split("# palette check")[0]
ns={}; exec(src,ns); sky=ns['sky']; sat=ns['sat']; lerp=ns['lerp']
N=64
vol=np.fromfile('../cloudnoise.bin',dtype=np.uint8).reshape(N,N,N,4).astype(np.float32)/255   # [z,y,x,c]
def T(p,L,ch):
    u=(p/L)*N-0.5
    c=[u[:,2],u[:,1],u[:,0]]
    return map_coordinates(vol[...,ch],c,order=1,mode='grid-wrap')
# ---- parameters (shared with shader) ----
H0,H1=1800.,3300.
L_SH,L_DT,L_COV=18000.,3500.,52000.
COVERAGE=0.55; ERODE=0.34; SIGMA=0.0105
def density(p,detail=True):
    h=np.clip((p[:,1]-H0)/(H1-H0),0,1)
    cov2=T(p*np.array([1,0,1])+np.array([0,9000.,0]),L_COV,0)
    hf=0.30+0.70*np.clip((cov2-0.35)/0.5,0,1)
    grad=np.clip(h/0.08,0,1)*(1-np.clip((h-hf*0.45)/(hf*0.55),0,1))
    shape=T(p,L_SH,0)
    local=np.clip(COVERAGE*(0.55+0.9*cov2),0,1)
    thr=0.96-0.32*local
    d=np.clip((shape-thr)/(1-thr),0,1)*grad
    if detail:
        dt=0.5*T(p,L_DT,1)+0.3*T(p,L_DT*0.5,2)+0.2*T(p,L_DT*0.25,3)
        d=np.clip((d-dt*ERODE*(1.0-0.5*h))/(1-ERODE),0,1)
    return d
def hgp(c,g): return (1-g*g)/(4*np.pi*np.power(1+g*g-2*g*c,1.5))
def render(sun_el,sun_az,cam_az,cam_pitch,W=640,Hh=360,fov=70,alt=1200.,steps=28,cam_xz=(0,0)):
    s=np.array([np.cos(np.radians(sun_el))*np.sin(np.radians(sun_az)),np.sin(np.radians(sun_el)),np.cos(np.radians(sun_el))*np.cos(np.radians(sun_az))])
    az=np.radians(cam_az); p=np.radians(cam_pitch)
    f=np.array([np.cos(p)*np.sin(az),np.sin(p),np.cos(p)*np.cos(az)])
    r=np.cross(f,[0,1,0]); r/=np.linalg.norm(r); u=np.cross(r,f)
    tx=np.tan(np.radians(fov/2)); ty=tx*Hh/W
    xs=(np.arange(W)+0.5)/W*2-1; ys=1-(np.arange(Hh)+0.5)/Hh*2
    X,Y=np.meshgrid(xs,ys)
    v=f[None,None,:]+X[...,None]*tx*r+Y[...,None]*ty*u
    v/=np.linalg.norm(v,axis=2,keepdims=True); v=v.reshape(-1,3)
    bg=sky(v,s); vy=v[:,1]
    ok=np.abs(vy)>0.012
    ta=(H0-alt)/np.where(ok,vy,1.0); tb=(H1-alt)/np.where(ok,vy,1.0)
    t0=np.maximum(np.minimum(ta,tb),0); t1=np.maximum(ta,tb)
    ok=ok&(t1>0); t1=np.minimum(t1,t0+18000)
    idx=np.where(ok)[0]; n=len(idx); vv=v[idx]; a0=t0[idx]; a1=t1[idx]
    dt=(a1-a0)/steps
    Tr=np.ones(n,np.float32); col=np.zeros((n,3),np.float32)
    mu=vv@s
    sun_col=np.array([1.0,0.95,0.86])*2.3
    rr=np.random.default_rng(0).random(n).astype(np.float32)
    cam=np.array([cam_xz[0],alt,cam_xz[1]])
    for i in range(steps):
        t=a0+(i+rr)*dt
        p=cam[None,:]+vv*t[:,None]
        d=density(p)
        m=d>0.003
        if not m.any(): continue
        pm=p[m]; dm=d[m]; dtm=dt[m]
        tau=np.zeros(len(pm),np.float32)
        for ls in (90.,250.,520.,900.):
            tau+=density(pm+s[None,:]*ls,detail=False)*ls*0.5
        h=np.clip((pm[:,1]-H0)/(H1-H0),0,1)
        # 3-octave multiple-scattering approximation
        Lsun=0
        for o in range(3):
            a=0.55**o; b=0.5**o; c=0.5**o
            ph=0.5*hgp(mu[m]*c,0.55*c+0.001)+0.5*hgp(mu[m]*c,-0.2*c)
            Lsun=Lsun+b*np.exp(-tau*SIGMA*a)*ph
        Lsun=Lsun*4*np.pi*0.42
        powder=1-np.exp(-dm*SIGMA*dtm*2.0)
        amb_top=np.array([0.66,0.78,1.0]); amb_bot=np.array([0.34,0.42,0.58])
        amb=amb_bot[None,:]*(1-h[:,None])+amb_top[None,:]*h[:,None]
        Sx=sun_col[None,:]*(Lsun*(0.55+0.45*powder*2.0))[:,None]+amb*0.9
        ext=np.exp(-dm*SIGMA*dtm); a_=1-ext
        col[m]+=(Tr[m]*a_)[:,None]*Sx
        Tr[m]*=ext
    # aerial perspective
    hv=np.stack([vv[:,0],np.full(n,0.02),vv[:,2]],1); hv/=np.linalg.norm(hv,axis=1,keepdims=True)
    hz=sky(hv,s)
    alpha=1-Tr; cl=sat(col/np.maximum(alpha,1e-4)[:,None])
    fade=np.exp(-a0/45000.)
    cl=lerp(hz,cl,fade[:,None])
    out=bg.copy(); out[idx]=lerp(bg[idx],cl,np.clip(alpha,0,1)[:,None])
    return (np.clip(out,0,1).reshape(Hh,W,3)*255).astype(np.uint8)
if __name__=='__main__':
    t=time.time()
    a=render(38,40,20,12,alt=1000.)
    b=render(28,200,150,4,alt=2400.)
    print('s',round(time.time()-t,1))
    Image.fromarray(np.concatenate([a,b],axis=1)).save(sys.argv[1] if len(sys.argv)>1 else 'proto.png')
