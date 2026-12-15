function r=outer30(y,cmd,g,opt)
%#codegen
% opt = [mode DOB RLS counts_per_rev decoupling]; mode 1 iq, 2 speed, 3 position.
persistent n z correction base wr
if isempty(n), n=0; z=0; correction=0; base=0; wr=0; end
T=g(1); J=g(6); B=g(7); Kt=g(8); I=g(10); mm=g(12);
if opt(3)>0
    [J,B,~,~]=identify13(y(2),y(3),T,Kt,J,B);
end
tau=dob14(y(2),y(3),T,Kt,J,B,100,0.24);
comp=opt(2)*tau/Kt;
if opt(1)==1
    base=cmd(1);
else
    if mod(n,20)==0, correction=g(17)*(cmd(1)/mm-y(4)); end
    if mod(n,10)==0
        wr=cmd(1); ff=0;
        if opt(1)==3
            wr=correction+cmd(2)/mm; ff=(J*cmd(3)+B*cmd(2))/(Kt*mm);
        end
        wr=min(g(11),max(-g(11),wr));
        e=wr-y(3); base=g(15)*e+z+ff;
        raw=base+comp;
        if (raw-min(I,max(-I,raw)))*e<=0, z=z+10*T*g(16)*e; end
    end
end
r=[0;min(I,max(-I,base+comp));wr;tau;J;B];
n=mod(n+1,20);
end
