function [u,ir,wr]=controller12(cmd,mode,i,w,theta,g,v,a)
%#codegen
% Position correction at 500 Hz, planned velocity and inverse dynamics at 1 kHz.
% cmd in mm, v in mm/s, a in mm/s^2. 0 feedback, 1 velocity, 2 dual.
persistent n zi zv refI refW correction
if isempty(n)
    n=0; zi=0; zv=0; refI=0; refW=0; correction=0;
end
T=g(6); U=g(7); I=g(8); W=g(9); mm=g(10); nv=g(11); np=g(12);
if mod(n,np)==0
    correction=g(5)*(cmd/mm-theta);
end
if mod(n,nv)==0
    target=correction;
    ff=0;
    if mode>=1, target=target+v/mm; end
    if mode==2, ff=(g(13)*a+g(14)*v)/(g(15)*mm); end
    refW=min(W,max(-W,target));
    [refI,zv]=pi_step(refW-w,zv,g(3),g(4),nv*T,I,ff);
end
[u,zi]=pi_step(refI-i,zi,g(1),g(2),T,U,0);
ir=refI; wr=refW; n=mod(n+1,nv*np);
end
function [out,z]=pi_step(e,z,kp,ki,dt,limit,ff)
raw=kp*e+z+ff; out=min(limit,max(-limit,raw));
if (raw-out)*e<=0
    z=z+ki*dt*e;
end
end
