function xn=plant30(x,duty,loadData,g)
%#codegen
% Average two-level bridge. Stationary alpha-beta SPMSM integrated by RK4.
ph=g(9)*(duty-sum(duty)/3);
u=[ph(1);(ph(2)-ph(3))/sqrt(3)];
h=g(1);
k1=rhs(x,u,loadData,g);
k2=rhs(x+h*k1/2,u,loadData,g);
k3=rhs(x+h*k2/2,u,loadData,g);
k4=rhs(x+h*k3,u,loadData,g);
xn=x+h*(k1+2*k2+2*k3+k4)/6;
end
function f=rhs(x,u,d,g)
a=g(4)*x(4); s=sin(a); c=cos(a); emf=g(4)*x(3)*g(5);
te=g(8)*(-s*x(1)+c*x(2));
dw=(te-g(7)*d(3)*x(3)-d(1))/(g(6)*d(2));
if d(4)>0.5, dw=0; end
f=[(u(1)-g(2)*x(1)+emf*s)/g(3);(u(2)-g(2)*x(2)-emf*c)/g(3);dw;x(3)];
end
