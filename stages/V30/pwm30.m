function duty=pwm30(v,y,g)
%#codegen
% Inverse Park at midpoint of the voltage hold and centered SVPWM.
ang=g(4)*(y(4)+0.5*g(1)*y(3)); c=cos(ang); s=sin(ang);
al=c*v(1)-s*v(2); be=s*v(1)+c*v(2);
u=[al;-al/2+sqrt(3)/2*be;-al/2-sqrt(3)/2*be];
u0=-(max(u)+min(u))/2;
duty=max(0,min(1,0.5+(u+u0)/g(9)));
end
