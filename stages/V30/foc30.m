function v=foc30(y,r,g,opt)
%#codegen
% d and q PI with back calculation and optional cross-coupling cancellation.
persistent zd zq
if isempty(zd), zd=0; zq=0; end
we=g(4)*y(3);
ed=r(1)-y(1); eq=r(2)-y(2);
d=g(13)*ed+zd-opt(5)*we*g(3)*y(2);
q=g(13)*eq+zq+opt(5)*we*(g(3)*y(1)+g(5));
scale=min(1,(g(9)/sqrt(3))/max(hypot(d,q),1e-12));
vd=d*scale; vq=q*scale;
zd=zd+g(1)*(g(14)*ed+g(14)/g(13)*(vd-d));
zq=zq+g(1)*(g(14)*eq+g(14)/g(13)*(vq-q));
v=[vd;vq;scale];
end
