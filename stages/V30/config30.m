function [g,p]=config30()
% SPMSM, physical units, peak current convention. Change motor data here.
T=1e-4; R=0.65; L=1.5e-3; pairs=4; flux=0.020;
J=2e-4; B=4e-4; Kt=1.5*pairs*flux;
wc=3000; wn=210; zeta=1; Kpos=45;
g=[T R L pairs flux J B Kt 48 8 160 10/(2*pi) ...
    L*wc R*wc (2*zeta*wn*J-B)/Kt J*wn^2/Kt Kpos];
p.Vmax=200; p.Amax=1000; p.Jmax=10000;
end
