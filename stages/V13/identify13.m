function [J,B,loadHat,ready]=identify13(i,w,T,Kt,J0,B0)
%#codegen
% 100-sample trapezoidal torque balance. No reference or plant truth.
persistent lastI lastW startW si sw n P beta G juse buse ok
if isempty(n)
    n=0; lastI=i; lastW=w; startW=w; si=0; sw=0;
    P=100*eye(3); beta=[1;1;0]; G=zeros(3);
    juse=J0; buse=B0; ok=0;
else
    si=si+(lastI+i)*0.5; sw=sw+(lastW+w)*0.5;
    n=n+1; lastI=i; lastW=w;
end
if n==100
    phi=[J0*(w-startW)/(n*T);B0*sw/n;0.05]/0.1;
    y=Kt*si/(n*0.1);
    lambda=0.98;
    G=lambda*G+(1-lambda)*(phi*phi');
    ok=double(det(G)>1e-5);
    if abs(phi(1))+abs(phi(2))>0.025
        gain=P*phi/(lambda+phi'*P*phi);
        beta=beta+gain*(y-phi'*beta);
        P=(P-gain*phi'*P)/lambda;
        P=(P+P')/2;
        if trace(P)>1e5
            P=100*eye(3); G=zeros(3); ok=0;
        end
        if ok>0 && all(beta(1:2)>0.35) && all(beta(1:2)<2.2)
            juse=juse+0.15*(J0*beta(1)-juse);
            buse=buse+0.15*(B0*beta(2)-buse);
        end
    end
    n=0; startW=w; si=0; sw=0;
end
J=juse; B=buse; loadHat=0.05*beta(3); ready=ok;
end
