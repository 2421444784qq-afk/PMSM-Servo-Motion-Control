function logvec=axis13(x,r,g,adaptive)
%#codegen
% Only measured current and speed go to identification.
[J,B,bias,ready]=identify13(x(1)+r(4),x(2)+r(5),g(6),g(15),g(13),g(14));
h=g;
if adaptive>0
    h(13)=J; h(14)=B;
end
[u,ir,wr]=controller12(r(1),2,x(1),x(2),x(3),h,r(2),r(3));
logvec=[u;ir;wr;J;B;bias;ready;x(1);x(2);x(3)];
end
