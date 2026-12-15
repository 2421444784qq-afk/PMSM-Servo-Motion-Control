"""Independent numerical reference, requires numpy, scipy and matplotlib."""
from pathlib import Path
import numpy as np
from scipy.linalg import expm
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import csv
out=Path(__file__).resolve().parent/'reference'
out.mkdir(exist_ok=True)
dt=.0001
t=np.arange(12001)*dt
mm=10/(2*np.pi)
M=expm(dt*np.array([[-600,-40,0,500,0],[400,-2,0,0,-5000],[0,1,0,0,0],[0]*5,[0]*5]))
def profile(d,trap=False):
    # Superimpose delayed ramps or parabolas, independently of MATLAB's segment evaluator.
    D=abs(d); r=lambda h:np.maximum(t-h,0)
    if trap:
        h=min(.2,np.sqrt(D/1000)); b=max(.2,D/200) if h==.2 else h
        tf=h+b
        q=np.array([500*(r(0)**2-r(h)**2-r(b)**2+r(tf)**2),
            1000*(r(0)-r(h)-r(b)+r(tf)),1000*((t<h)*1-(t>=b)+(t>=tf)),t*0])
    else:
        h=min(.1,(D/20000)**(1/3))
        b=min(.2,(-h+np.sqrt(h*h+4*D/(10000*h)))/2) if D>20 else h
        c=max(b+h,D/200)
        tf=h+b+c
        q=np.zeros((4,len(t)))
        for a in [0,1]:
            for i in [0,1]:
                for j in [0,1]:
                    s=a*h+i*b+j*c
                    u=r(s)
                    q+=10000*(-1)**(a+i+j)*np.array([u**3/6,u*u/2,u,(t>=s).astype(float)])
    assert np.max(abs(q[0,t>=tf]-D))<1e-7
    assert np.min(np.diff(q[0]))>-1e-8
    assert (abs(q[1:]).max(axis=1)<=[200.00001,1000.00001,10000.00001]).all()
    q[:,t>=tf]=0; q[0,t>=tf]=D
    return np.sign(d)*q,tf
for d in [-100,-45,-.2,0,1,20,50,100]:
    for trap in (True,False): profile(d,trap)
def pi(e,z,k,l,lim):
    raw=e*k+z
    y=max(-lim,min(lim,raw))
    return y,z+(l*e if (raw-y)*e<=0 else 0)
fig,ax=plt.subplots(3,2,figsize=(11,7),sharex=True,layout='constrained')
rows=[]
for k,(name,d) in enumerate(zip('open current speed step trap scurve reverse short load'.split(),[6,1,60,10,100,100,-100,1,100])):
    if k<4: cmd=d*(t>=.02); tf=.02
    else: q,tf=profile(d,k==4); cmd=q[0]
    x=np.zeros(3); zi=zv=wr=ir=0; y=[]
    for n,r in enumerate(cmd):
        i,w,a=x
        if k>=3 and n%20==0: wr=max(-160,min(160,45*(r/mm-a)))
        if k==2: wr=r
        if k>=2 and n%10==0: ir,zv=pi(wr-w,zv,1.045,.11025,8)
        if k==1: ir=r
        if k==0: u=r
        else: u,zi=pi(ir-i,zi,5,.3,48)
        y.append((i,w,a*mm,u,ir))
        x=M[:3]@[i,w,a,u,.08 if k==8 and t[n]>=.4 else 0]
    i,w,pos,u,ir=np.array(y).T
    e=cmd-pos
    assert max(abs(u))<=48 and max(abs(ir))<=8
    if k==0: assert abs(w[-1]-6/.086)<.01
    if k==1: assert abs(i[1200]-1)<.01
    if k==2: assert abs(w[-1]-60)<.01
    if k>=3: assert max(abs(e[-501:]))<.01
    row=[name,tf,max(abs(i)),max(abs(u)),np.mean(e[t<=tf]**2)**.5 if k>=4 else '',max(abs(e)) if k>=3 else '',abs(e[-1]) if k>=3 else '']
    print(row); rows.append(row)
    if k in (4,5):
        a,b,c=ax[:,k-4]
        a.set_title('Trapezoidal velocity' if k==4 else 'Seven-segment S-curve',weight='bold')
        a.plot(t,cmd,'--',color='#dc7432',label='Command');a.plot(t,pos,color='#036571',label='Actual');a.legend()
        b.plot(t,e,color='#a64022'); c.plot(t,i,color='#036571');c.set_xlabel('Time (s)')
        for plot,label in zip([a,b,c],['Position (mm)','Error (mm)','Current (A)']):
            plot.set_ylabel(label);plot.grid(alpha=.25);plot.set_xlim(0,1.2)
fig.suptitle('Servo axis  /  Python numerical reference  •  100 mm',fontsize=16)
fig.savefig(out/'tracking.png',dpi=145)
with open(out/'metrics.csv','w',newline='') as f:
    w=csv.writer(f);w.writerow('case refEnd_s peak_A peak_V motionRMSE_mm peakError_mm finalError_mm'.split());w.writerows(rows)
