function [u, dbg, stop] = controller_step(zm, t, CT, REF)
%CONTROLLER_STEP  ESP32'de kosacak ayrik denetleyicinin bir adimi (Ts periyotla cagrilir).
%
%   zm  : gercek durum (sensor modeli burada olusturulur)
%   t   : zaman [s]
%   CT  : denetleyici parametreleri (pack_for_sim.m)
%   REF : referans yorunge, satirlar [t X Y psi v w]
%   u   : [uL; uR] motor gerilim komutu [V]
%   dbg : kayit icin ara degiskenler (asagidaki liste)
%   stop: robot dustu ise 1 (simulasyonu durdurur)
%
%   Katmanlar:
%     1) Sensor modeli: IMU egimi (gurultu + sabit hata), gyro, enkoder kuantalama
%     2) Kestirim: enkoder + IMU'dan yol/hiz, gyro + enkoderden sapma, odometri
%     3) Yol takibi (Kanayama): referans pozdan v_cmd, w_cmd uretir
%     4) Denge: LQR + ileri besleme, u0 = -K [s - s_ref; v - v_cmd; th - th_ff; thd] + u_ff
%     5) Sapma: PID, Delta
%     6) Motor komutu: uL = u0 - Delta, uR = u0 + Delta, olu bolge telafisi, doyma
%
%   Kalici degiskenler her simulasyon basinda sifirlanir (MATLAB modunda
%   'clear controller_step' ile).

persistent init sref vcmd psic yawI psih Xh Yh aLp aRp vfilt idx af
if isempty(init)
    init = 1; sref = 0; vcmd = 0; psic = 0; yawI = 0; psih = 0;
    Xh = REF(1,2); Yh = REF(1,3); psih = REF(1,4); psic = REF(1,4);
    aLp = 0; aRp = 0; vfilt = 0; idx = 1; af = 0;
end
Ts = CT.Ts;

%% 1) sensorler
x = zm(1); th = zm(3); thd = zm(4); psi = zm(5); psid = zm(6);
nz = CT.noise;
th_m  = th  + CT.imu_bias + nz*CT.sig_th*randn;
thd_m = thd + nz*CT.sig_thd*randn;
gz_m  = psid + CT.gz_bias + nz*CT.sig_gz*randn;
% enkoder teker-govde BAGIL acisini olcer: alpha = s/r - th, kuantali
q  = 2*pi/CT.cpr;
sL = x - psi*CT.d/2 + CT.psi0*CT.d/2;  sR = x + psi*CT.d/2 - CT.psi0*CT.d/2;
aL = floor((sL/CT.r - th)/q)*q;
aR = floor((sR/CT.r - th)/q)*q;
if init == 1
    aLp = aL; aRp = aR; init = 2;
end

%% 2) kestirim
s_h  = CT.r*((aL + aR)/2 + th_m);                       % kat edilen yol
v_raw = CT.r*(((aL - aLp) + (aR - aRp))/(2*Ts) + thd_m); % hiz
vfilt = 0.5*vfilt + 0.5*v_raw;                           % 2 ornek ortalama
v_h = vfilt;
aLp = aL; aRp = aR;
psi_enc = CT.psi0 + CT.r*(aR - aL)/CT.d;
psih = 0.98*(psih + gz_m*Ts) + 0.02*psi_enc;             % gyro + enkoder fuzyonu
Xh = Xh + v_h*cos(psih)*Ts;
Yh = Yh + v_h*sin(psih)*Ts;

%% 3) referans (dogrusal ara degerleme) ve yol takibi
N = size(REF,1);
while idx < N-1 && REF(idx+1,1) <= t
    idx = idx + 1;
end
t0 = REF(idx,1); t1 = REF(idx+1,1);
lam = min(max((t - t0)/max(t1 - t0, 1e-9), 0), 1);
Rr = REF(idx,:) + lam*(REF(idx+1,:) - REF(idx,:));
Xr = Rr(2); Yr = Rr(3); psir = Rr(4); vr = Rr(5); wr = Rr(6);

dX = Xr - Xh; dY = Yr - Yh;
ex =  cos(psih)*dX + sin(psih)*dY;
ey = -sin(psih)*dX + cos(psih)*dY;
ep = atan2(sin(psir - psih), cos(psir - psih));
vc = vr*cos(ep) + CT.kx*ex;
wc = wr + vr*(CT.ky*ey + CT.kpsi*sin(ep));
vc = min(max(vc, -CT.vmax), CT.vmax);
wc = min(max(wc, -CT.wmax), CT.wmax);
% ivme sinirli hiz komutu ve yol referansi
dv = min(max(vc - vcmd, -CT.amax*Ts), CT.amax*Ts);
vcmd = vcmd + dv;
sref = sref + vcmd*Ts;
% ileri besleme: istenen ivme icin gereken egim ve gerilim (dogrusal modelden)
af = af + (dv/Ts - af)*Ts/CT.tau_ff;           % suzulmus ivme komutu
thff = CT.FF(1,1)*vcmd + CT.FF(1,2)*af;
uff  = CT.FF(2,1)*vcmd + CT.FF(2,2)*af;

%% 4) denge (LQR + ileri besleme)
e  = [s_h - sref; v_h - vcmd; th_m - thff; thd_m];
u0 = -(CT.K(1)*e(1) + CT.K(2)*e(2) + CT.K(3)*e(3) + CT.K(4)*e(4)) + uff;

%% 5) sapma (PID)
psic = psic + wc*Ts;
% referans ile kestirim arasindaki fark 0.5 rad'i gecmesin (sarim onleme)
psic = psih + min(max(psic - psih, -0.5), 0.5);
epsi = psic - psih;
yawI = min(max(yawI + epsi*Ts, -0.2), 0.2);
Delta = CT.Kp_psi*epsi + CT.Kd_psi*(wc - gz_m) + CT.Ki_psi*yawI;

%% 6) motor komutu
uL = u0 - Delta;  uR = u0 + Delta;
if CT.db_comp > 0
    if abs(uL) > 0.02, uL = uL + sign(uL)*CT.Vdb; end
    if abs(uR) > 0.02, uR = uR + sign(uR)*CT.Vdb; end
end
Vav = CT.Vbatt - CT.Vdrop;
uL = min(max(uL, -Vav), Vav);
uR = min(max(uR, -Vav), Vav);

fallen = abs(th_m) > CT.fall_rad;
if fallen
    uL = 0; uR = 0;        % guvenlik: motorlari kes
end
u = [uL; uR];
stop = double(abs(th) > CT.stop_rad);

dbg = [sref; vcmd; psic; wc; Xr; Yr; psir; th_m; s_h; v_h; Xh; Yh; psih; u0; Delta; double(fallen)];
end
