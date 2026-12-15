function xn=motor13(x,signals,dist,M0,M1)
%#codegen
z=[x(1);x(2);x(3);signals(1);dist(1)];
if dist(2)>0.5
    xn=M1*z;
else
    xn=M0*z;
end
end
