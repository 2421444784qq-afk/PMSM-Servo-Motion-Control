function p=servo_config()
% Illustrative SI motor constants. Position commands in mm.
p.R=1.2; p.L=0.002; p.Kt=0.08; p.Ke=0.08;
p.J=0.00020; p.B=0.0004; p.pitch=10;
p.mm=p.pitch/(2*pi);
p.T=1e-4; p.U=48; p.I=8; p.W=160;
p.Vmax=200; p.Amax=1000; p.Jmax=10000;
p.Nv=10; p.Np=20;
wc=2500; wn=210; zeta=1;
p.k=[p.L*wc p.R*wc (2*zeta*wn*p.J-p.B)/p.Kt wn^2*p.J/p.Kt 45];
A=[-p.R/p.L -p.Ke/p.L 0;p.Kt/p.J -p.B/p.J 0;0 1 0];
B=[1/p.L 0;0 -1/p.J;0 0];
M=expm([A B;zeros(2,5)]*p.T);
p.Ad=M(1:3,1:3); p.Bd=M(1:3,4:5);
end
