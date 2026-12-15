function logvec=axis14(x,r,g,dobOn)
%#codegen
im=x(1)+r(4); wm=x(2)+r(5);
[J,B,bias,ready]=identify13(im,wm,g(6),g(15),g(13),g(14));
h=g; h(13)=J; h(14)=B;
tau=dob14(im,wm,g(6),g(15),J,B,g(16),g(17));
comp=dobOn*tau/g(15);
[u,ir,wr]=controller14(r(1),im,wm,x(3),h,r(2),r(3),comp);
logvec=[u;ir;wr;J;B;bias;ready;x(1);x(2);x(3);tau;comp];
end
