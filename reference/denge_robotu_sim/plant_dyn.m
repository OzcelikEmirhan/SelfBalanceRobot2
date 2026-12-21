function [zdot, aux] = plant_dyn(z, u, t, PL)
%PLANT_DYN  Tekerlekli ters sarkacin dogrusal olmayan dinamigi (Simulink ve MATLAB ortak).
%
%   z   = [x; v; th; thd; psi; psid; X; Y]
%         x    : teker merkezinin kat ettigi yol [m]
%         v    : ileri hiz [m/s]
%         th   : govde egimi, one egilme + [rad]
%         thd  : egim hizi [rad/s]
%         psi  : sapma (yaw) acisi [rad], psid: sapma hizi
%         X, Y : zemindeki konum [m]
%   u   = [uL; uR] motor gerilimleri [V]
%   t   = zaman (itme bozucusu icin)
%   PL  = sayisal parametre yapisi (pack_for_sim.m)
%   aux = [iL; iR; tauL; tauR]  motor akimlari [A] ve cikis torklari [N m]
%
%   Lagrange denklemleri (bkz. dokuman, bolum 3):
%   [M11 M12; M12 M22] [xdd; thdd] = [tau/r + mb l sin(th) thd^2 + F;
%                                      -tau + mb g l sin(th) + F h cos(th)]

x = z(1); v = z(2); th = z(3); thd = z(4); psi = z(5); psid = z(6); %#ok<NASGU>
r = PL.r; d = PL.d;

% teker-govde bagil acisal hizlari
aL = (v - psid*d/2)/r - thd;
aR = (v + psid*d/2)/r - thd;

% DC motor (enduktans ihmal) + Coulomb surtunmesi (yumusatilmis)
iL = (u(1) - PL.Ke*aL) / PL.R;
iR = (u(2) - PL.Ke*aR) / PL.R;
tL = PL.Kt*iL - PL.tauf*tanh(aL/0.05);
tR = PL.Kt*iR - PL.tauf*tanh(aR/0.05);
tau = tL + tR;

% itme bozucusu: govdeye h yuksekliginde yatay kuvvet
F = 0;
if t >= PL.push_t && t < PL.push_t + PL.push_dur
    F = PL.push_F;
end

M11 = PL.mb + 2*PL.mw + 2*(PL.Iw + PL.Jr)/r^2;
M12 = PL.mb*PL.l*cos(th) - 2*PL.Jr/r;
M22 = PL.Ib + PL.mb*PL.l^2 + 2*PL.Jr;
rhs1 = tau/r + PL.mb*PL.l*sin(th)*thd^2 + F;
rhs2 = -tau + PL.mb*PL.g*PL.l*sin(th) + F*PL.push_h*cos(th);
det_ = M11*M22 - M12^2;
xdd  = ( M22*rhs1 - M12*rhs2) / det_;
thdd = (-M12*rhs1 + M11*rhs2) / det_;

psidd = (d/(2*r)) * (tR - tL) / PL.Jyaw;

zdot = [v; xdd; thd; thdd; psid; psidd; v*cos(psi); v*sin(psi)];
aux  = [iL; iR; tL; tR];
end
