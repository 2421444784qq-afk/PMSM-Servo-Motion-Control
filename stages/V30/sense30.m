function y=sense30(x,g,opt)
%#codegen
% Three phase current measurement, Clarke, Park. Optional finite encoder.
persistent prev
if isempty(prev), prev=0; end
ia=x(1); ib=-0.5*x(1)+sqrt(3)/2*x(2); ic=-ia-ib;
theta=x(4); w=x(3);
if opt(4)>0
    step=2*pi/opt(4);
    theta=round(theta/step)*step;
    w=(theta-prev)/g(1);
end
prev=theta;
al=(2*ia-ib-ic)/3; be=(ib-ic)/sqrt(3);
ang=g(4)*theta; c=cos(ang); s=sin(ang);
y=[c*al+s*be;-s*al+c*be;w;theta;ia;ib;ic];
end
