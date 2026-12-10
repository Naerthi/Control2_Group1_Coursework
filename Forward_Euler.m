clear
clc

ts = 0.002;
Rm = 7.5;
kt = 0.042;
km = 0.042;
mr = 0.095;
r = 0.085;
Jr = mr*r^2/3;
br = 1e-3;
mp = 0.024;
Lp = 0.129;
l = Lp/2;
Jp = mp*Lp^2/3;
bp = 5e-5;
g = 9.81;


dem = Jp*(Jr+mp*r^2)-mp^2*l^2*r^2;
a = mp^2*l^2*r*g/dem;
b = -Jp*(br+kt*km/Rm)/dem;
c = -mp*l*r*bp/dem;
d = mp*g*l*(Jr + mp*r^2)/dem;
e = -mp*l*r*(br + kt*km/Rm)/dem;
f = -bp*(Jr + mp*r^2)/dem;
h = Jp*(kt/Rm)/dem;
k = mp*l*r*(kt/Rm)/dem;


A = [0 0 1 0;
     0 0 0 1;
     0 a b c;
     0 d e f];

B = [0;
     0;
     h;
     k];

C = [1 0 0 0;
     0 1 0 0];

D = [0;
     0];


Ad = eye(4)+ts*A;
Bd = ts*B;
Cd = C;
Dd = D;

% drop in code values
% Ad = [1   0                   0.002               0                ;
%       0   1                   0                   0.002            ;
%       0   0.110305049453410   0.990922374988517  -0.000363182935244;
%       0   0.337161967483021  -0.008972071232280   0.998889883340699];
% 
% 
% Bd = [0                ;
%       0                ;
%       0.041155035673822;
%       0.040676488747382]