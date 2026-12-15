function [u,ir,wr]=controller14(cmd,i,w,theta,g,v,a,comp)
%#codegen
persistent n zi zv baseI refW correction
if isempty(n)
    n=0; zi=0; zv=0; baseI=0; refW=0; correction=0;
end
T=g(6); U=g(7); I=g(8); W=g(9); mm=g(10); nv=g(11); np=g(12);
if mod(n,np)==0
    correction=g(5)*(cmd/mm-theta);
end
if mod(n,nv)==0
    refW=min(W,max(-W,correction+v/mm));
    ff=(g(13)*a+g(14)*v)/(g(15)*mm);
    ev=refW-w;
    baseI=g(3)*ev+zv+ff;
    raw=baseI+comp;
    if (raw-min(I,max(-I,raw)))*ev<=0
        zv=zv+g(4)*nv*T*ev;
    end
end
ir=min(I,max(-I,baseI+comp));
e=ir-i; raw=g(1)*e+zi; u=min(U,max(-U,raw));
if (raw-u)*e<=0, zi=zi+g(2)*T*e; end
wr=refW; n=mod(n+1,nv*np);
end
