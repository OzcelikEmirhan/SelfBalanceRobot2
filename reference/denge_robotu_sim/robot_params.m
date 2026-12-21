function P = robot_params(varargin)
%ROBOT_PARAMS  Denge robotunun tum fiziksel parametreleri (kutle, CG, atalet, motor).
%
%   P = robot_params()                  nominal robot (ilac kutusu 35 g, 3S batarya 10.8 V)
%   P = robot_params('kutu_g', 100)     ilac kutusu 100 g
%   P = robot_params('Vbatt', 6.6)      bos batarya
%   P = robot_params('Jm_carpan', 2)    rotor ataleti tahmini x2 (duyarlilik testi)
%
%   Koordinatlar: x ileri, y sol, z yukari. Orijin = iki teker merkezini
%   birlestiren aksin orta noktasi. Birimler SI (kg, m, s, V, A).
%
%   Parca tablosu (P.parts) CAD hazir olunca CAD'in kutle ozellikleriyle
%   degistirilmelidir. Her satir: ad, grup, kutle [kg], sekil, boyut, konum.
%     sekil 'box' : boyut = [lx ly lz]
%     sekil 'cyl' : boyut = [R L eksen]   (eksen 1=x, 2=y, 3=z)
%     sekil 'tube': boyut = [Ri Ro L eksen]

o = struct('kutu_g', 35, 'Vbatt', 10.8, 'Jm_carpan', 1.0);
for k = 1:2:numel(varargin)
    o.(varargin{k}) = varargin{k+1};
end

%% ---------------------------------------------------------------- parcalar
T = {
% ad                                   grup          kutle   sekil   boyut                     konum [x y z]
'Motor sol (JGB37-520 + enkoder)'      'tahrik'      0.175   'cyl'   [0.0175 0.075 2]          [ 0.000  0.0455 0.000 ]
'Motor sag (JGB37-520 + enkoder)'      'tahrik'      0.175   'cyl'   [0.0175 0.075 2]          [ 0.000 -0.0455 0.000 ]
'Motor kelepcesi sol'                  'sasi'        0.010   'box'   [0.040 0.012 0.042]       [ 0.000  0.075  0.000 ]
'Motor kelepcesi sag'                  'sasi'        0.010   'box'   [0.040 0.012 0.042]       [ 0.000 -0.075  0.000 ]
'Yan duvar sol (motor tasiyici)'       'sasi'        0.0125  'box'   [0.090 0.004 0.040]       [ 0.000  0.082  0.020 ]
'Yan duvar sag (motor tasiyici)'       'sasi'        0.0125  'box'   [0.090 0.004 0.040]       [ 0.000 -0.082  0.020 ]
'Alt kat plaka'                        'sasi'        0.045   'box'   [0.090 0.150 0.004]       [ 0.000  0.000  0.020 ]
'Sarj kontaklari + IR alici (on yuz)'  'istasyon'    0.020   'box'   [0.012 0.060 0.020]       [ 0.051  0.000  0.010 ]
'Motor surucu 15 A + sigorta'          'elektronik'  0.040   'box'   [0.050 0.060 0.020]       [ 0.000  0.040  0.032 ]
'Buck regulator + ana anahtar'         'elektronik'  0.020   'box'   [0.040 0.040 0.015]       [ 0.000 -0.040  0.0295]
'IMU'                                  'elektronik'  0.003   'box'   [0.020 0.016 0.004]       [ 0.000  0.000  0.026 ]
'ESP32 DevKit'                         'elektronik'  0.012   'box'   [0.028 0.055 0.013]       [ 0.020  0.000  0.045 ]
'Sarj modulu'                          'elektronik'  0.015   'box'   [0.025 0.040 0.010]       [-0.025  0.000  0.045 ]
'Konnektorler, pin header'             'elektronik'  0.005   'box'   [0.060 0.060 0.010]       [ 0.000  0.000  0.040 ]
'Kablolar (dagitik)'                   'elektronik'  0.030   'box'   [0.080 0.140 0.060]       [ 0.000  0.000  0.050 ]
'3S 18650 paket + BMS (orta kat alti)' 'enerji'      0.150   'box'   [0.056 0.070 0.019]       [ 0.000  0.000  0.0775]
'Dikme 1 (M3, 121 mm)'                 'sasi'        0.010   'cyl'   [0.0025 0.121 3]          [ 0.038  0.068  0.0825]
'Dikme 2'                              'sasi'        0.010   'cyl'   [0.0025 0.121 3]          [ 0.038 -0.068  0.0825]
'Dikme 3'                              'sasi'        0.010   'cyl'   [0.0025 0.121 3]          [-0.038  0.068  0.0825]
'Dikme 4'                              'sasi'        0.010   'cyl'   [0.0025 0.121 3]          [-0.038 -0.068  0.0825]
'Orta kat plaka'                       'sasi'        0.050   'box'   [0.090 0.150 0.004]       [ 0.000  0.000  0.090 ]
'Ust kat plaka'                        'sasi'        0.045   'box'   [0.090 0.150 0.004]       [ 0.000  0.000  0.145 ]
'Ilac kutusu tepsisi (duvarli)'        'yuk'         0.030   'box'   [0.080 0.120 0.020]       [ 0.000  0.000  0.157 ]
'Acil stop butonu'                     'elektronik'  0.015   'cyl'   [0.011 0.030 3]           [-0.035  0.050  0.162 ]
'Ilac kutusu (100x50x25 mm)'           'yuk'         0.035   'box'   [0.050 0.100 0.025]       [ 0.000  0.000  0.1595]
};
% ilac kutusu kutlesi secenege gore
T{end,3} = o.kutu_g / 1000;

parts = struct('name', T(:,1), 'group', T(:,2), 'm', T(:,3), 'shape', T(:,4), ...
               'dims', T(:,5), 'pos', T(:,6));
for i = 1:numel(parts)
    parts(i).I_local = local_inertia(parts(i).m, parts(i).shape, parts(i).dims);
end
P.parts = parts;

%% ---------------------------------------------------------------- govde
[mb, cg, Icg, Iax] = assemble(parts);
P.body.m      = mb;
P.body.cg     = cg;            % [x y z] m, aks orta noktasina gore
P.body.I_cg   = Icg;           % 3x3, CG etrafinda
P.body.I_axle = Iax;           % 3x3, aks orta noktasi etrafinda
[V, D] = eig(Icg);
P.body.I_principal = diag(D).';
P.body.principal_axes = V;

%% ---------------------------------------------------------------- tekerler
w.r  = 0.0325;  % yaricap [m]  (Ø65 mm)
w.w  = 0.026;   % genislik [m]
w.parts = { 'gobek + 6 mm altigen kaplin', 0.020, 'cyl',  [0.022 0.026 2];
            'lastik',                    0.020, 'tube', [0.022 0.0325 0.026 2] };
w.m = 0; Iw = zeros(3);
for i = 1:size(w.parts,1)
    w.m = w.m + w.parts{i,2};
    Iw  = Iw + local_inertia(w.parts{i,2}, w.parts{i,3}, w.parts{i,4});
end
w.I_spin = Iw(2,2);   % kendi ekseni (y) etrafinda
w.I_diam = Iw(1,1);   % cap ekseni etrafinda
P.wheel = w;
P.geo.d     = 0.200;  % iz genisligi (teker merkezleri arasi) [m] -- motor boyu olculunce guncelle
P.geo.depth = 0.090;  % govde derinligi (x) [m]
P.geo.width = 0.150;  % kat plakasi genisligi (y) [m]

%% ---------------------------------------------------------------- motor
% JGB37-520 12 V 1000 RPM enkoderli (Robotistan). Veri: CHIHAI GM37-520 12 V 1:10 tablosu
% (bosta 960 rpm, <=0.16 A; kilitli 2 kg.cm, <=3.5 A). Motor gelince OLCULUP guncellenmeli.
m.Vn = 12.0; m.rpm_nl = 960; m.I_nl = 0.16; m.T_stall = 0.196; m.I_stall = 3.5; m.N = 10.0;
m.R     = m.Vn / m.I_stall;                         % sargi direnci [ohm]
m.Ke    = (m.Vn - m.I_nl*m.R) / (m.rpm_nl*2*pi/60); % zemk sabiti, cikis milinde [V s/rad]
m.Kt    = m.T_stall / m.I_stall;                    % tork sabiti (verim dahil) [N m/A]
m.eta   = m.Kt / m.Ke;                              % redukter verimi (tahmin)
m.tau_f = m.Kt * m.I_nl;                            % Coulomb surtunmesi [N m]
m.Jm    = 2.0e-6 * o.Jm_carpan;                     % rotor ataleti, 520 tipi (tahmin) [kg m^2]
m.Jr    = m.Jm * m.N^2;                             % tekere yansiyan rotor ataleti
m.V_deadband = m.tau_f * m.R / m.Kt;                % olu bolge gerilimi [V]
m.enc_ppr = 11;                                     % Hall enkoder darbe/motor turu
m.cpr = 4 * m.enc_ppr * m.N;                        % quadrature sayim / teker turu
P.motor = m;

%% ---------------------------------------------------------------- elektrik + sensor
P.elec.Vbatt = o.Vbatt;   % yuk altinda batarya gerilimi [V]
P.elec.Vdrop = 0.3;       % surucu dusumu [V]
P.sensor.Ts      = 0.005;           % kontrol periyodu (200 Hz)
P.sensor.sig_th  = deg2rad(0.1);    % egim kestirimi gurultusu
P.sensor.sig_thd = deg2rad(0.5);    % gyro y gurultusu
P.sensor.sig_gz  = deg2rad(0.5);    % gyro z gurultusu
P.g = 9.81;

%% ---------------------------------------------------------------- 2B model icin esdegerler
P.mb = mb;
P.l  = cg(3);           % CG'nin aks ustu yuksekligi
P.Ib = Icg(2,2);        % yunuslama (pitch) ataleti, CG etrafinda
P.mw = w.m;  P.r = w.r;  P.Iw = w.I_spin;  P.Jr = m.Jr;  P.d = P.geo.d;
% sapma (yaw) ataleti: govde (dikey eksen, aks ortasi) + tekerler + donen kutleler
P.Jyaw = Iax(3,3) + 2*(w.I_diam + w.m*(P.d/2)^2) + 2*(w.I_spin + m.Jr)*(P.d/(2*w.r))^2;
P.Jyaw_rotor_payi = 2*(w.I_spin + m.Jr)*(P.d/(2*w.r))^2;

% tum robot (govde + 2 teker)
mt = mb + 2*w.m;
cgt = (mb*cg + w.m*[0 P.d/2 0] + w.m*[0 -P.d/2 0]) / mt;
It = Iax;
for yy = [P.d/2, -P.d/2]
    It = It + parallel_axis(Iw, w.m, [0 yy 0]);
end
P.total.m = mt;
P.total.cg = cgt;
P.total.I_axle = It;
P.total.I_cg = parallel_axis(It, -mt, cgt);
P.opts = o;
end

%% ======================================================================
function I = local_inertia(m, shape, dm)
switch shape
    case 'box'
        lx = dm(1); ly = dm(2); lz = dm(3);
        I = diag([m*(ly^2+lz^2), m*(lx^2+lz^2), m*(lx^2+ly^2)]/12);
    case 'cyl'
        R = dm(1); L = dm(2); ax = dm(3);
        Ia = m*R^2/2; It = m*(3*R^2 + L^2)/12;
        d = [It It It]; d(ax) = Ia; I = diag(d);
    case 'tube'
        Ri = dm(1); Ro = dm(2); L = dm(3); ax = dm(4);
        Ia = m*(Ri^2 + Ro^2)/2; It = m*(3*(Ri^2 + Ro^2) + L^2)/12;
        d = [It It It]; d(ax) = Ia; I = diag(d);
    otherwise
        error('Bilinmeyen sekil: %s', shape);
end
end

function I = parallel_axis(I0, m, r)
r = r(:);
I = I0 + m*((r.'*r)*eye(3) - r*r.');
end

function [m, cg, Icg, Io] = assemble(parts)
m = sum([parts.m]);
cg = zeros(1,3);
for i = 1:numel(parts), cg = cg + parts(i).m*parts(i).pos; end
cg = cg / m;
Icg = zeros(3); Io = zeros(3);
for i = 1:numel(parts)
    Icg = Icg + parallel_axis(parts(i).I_local, parts(i).m, parts(i).pos - cg);
    Io  = Io  + parallel_axis(parts(i).I_local, parts(i).m, parts(i).pos);
end
end
