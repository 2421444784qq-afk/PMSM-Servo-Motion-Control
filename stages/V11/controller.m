function [u,ir,wr]=controller(cmd,mode,i,w,theta,g)
%#codegen
% mode 0 voltage, 1 current, 2 speed, 3 position (mm).
persistent n zi zv refI refW
if isempty(n)
    n=0; zi=0; zv=0; refI=0; refW=0;
end
T=g(6); U=g(7); I=g(8); W=g(9); mm=g(10); nv=g(11); np=g(12);
if mode==3 && mod(n,np)==0
    refW=min(W,max(-W,g(5)*(cmd/mm-theta)));
elseif mode==2
    refW=cmd;
end
if mode>=2 && mod(n,nv)==0
    [refI,zv]=pi_step(refW-w,zv,g(3),g(4),nv*T,I);
elseif mode==1
    refI=min(I,max(-I,cmd));
end
if mode==0
    u=min(U,max(-U,cmd));
else
    [u,zi]=pi_step(refI-i,zi,g(1),g(2),T,U);
end
ir=refI; wr=refW; n=mod(n+1,nv*np);
end
function [out,z]=pi_step(e,z,kp,ki,dt,limit)
raw=kp*e+z; out=min(limit,max(-limit,raw));
if (raw-out)*e<=0
    z=z+ki*dt*e;
end
end
