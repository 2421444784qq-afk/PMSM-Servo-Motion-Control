function tau=dob14(i,w,T,Kt,J,B,fc,bound)
%#codegen
% Average torque balance on the last interval, followed by the Q filter.
persistent ip wp est
if isempty(est)
    ip=i; wp=w; est=0;
else
    residual=Kt*(i+ip)*0.5-J*(w-wp)/T-B*(w+wp)*0.5;
    alpha=1-exp(-2*pi*fc*T);
    est=min(bound,max(-bound,est+alpha*(residual-est)));
    ip=i; wp=w;
end
tau=est;
end
