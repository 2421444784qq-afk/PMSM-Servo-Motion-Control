function [q,tf]=trajectory(kind,d,t,p)
% Rest-to-rest move from zero. Columns: mm, mm/s, mm/s^2, mm/s^3.
t=t(:); q=zeros(numel(t),4); D=abs(d);
V=p.Vmax; A=p.Amax; J=p.Jmax;
assert(all([V A J]>0) && isfinite(d));
if D==0, tf=0; return; end
if strcmp(kind,'trap')
    h=min(V/A,sqrt(D/A)); c=max(0,D/(A*h)-h);
    tf=2*h+c;
    k=t>=0 & t<h; u=t(k);
    q(k,1)=A*u.^2/2; q(k,2)=A*u; q(k,3)=A;
    k=t>=h & t<h+c;
    q(k,1)=A*h*(t(k)-h/2); q(k,2)=A*h;
    k=t>=h+c & t<tf; u=tf-t(k);
    q(k,1)=D-A*u.^2/2; q(k,2)=A*u; q(k,3)=-A;
elseif strcmp(kind,'scurve')
    h=min(A/J,sqrt(V/J)); b=max(0,V/(J*h)-h);
    c=D/V-2*h-b;
    if c<0
        c=0;
        if D<=2*J*h^3
            h=(D/(2*J))^(1/3); b=0;
        else
            b=(sqrt(h*h+4*D/(J*h))-3*h)/2;
        end
    end
    dt=[h b h c h b h]; jerk=J*[1 0 -1 0 -1 0 1];
    x=0; v=0; a=0; tf=0;
    for n=1:7
        j=jerk(n); r=dt(n); k=t>=tf & t<tf+r; u=t(k)-tf;
        q(k,1)=x+v*u+a*u.^2/2+j*u.^3/6;
        q(k,2)=v+a*u+j*u.^2/2;
        q(k,3)=a+j*u; q(k,4)=j;
        x=x+v*r+a*r^2/2+j*r^3/6; v=v+a*r+j*r^2/2;
        a=a+j*r; tf=tf+r;
    end
    assert(abs(x-D)<1e-8 && abs(v)+abs(a)<1e-7);
else
    error('Use trap or scurve');
end
q(t>=tf,1)=D; q=sign(d)*q;
end
