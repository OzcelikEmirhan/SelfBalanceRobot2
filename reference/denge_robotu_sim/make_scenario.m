function S = make_scenario(name, varargin)
%MAKE_SCENARIO  Test manevralarini ve rotalari referans yorungesine cevirir.
%
%   S = make_scenario('ileri_1m')
%   S = make_scenario('ozel', 'waypoints', [0 0; 0.6 0; 1.0 0.5; 1.6 0.5])
%   S = make_scenario('ozel', 'segments', {{'bekle',1},{'git',0.5},{'don',-90},{'git',0.3}})
%
%   Senaryolar (sartname testleri + ek testler):
%     statik          30 s statik denge (IMU 0.5 deg montaj hatasi ile)
%     toparlanma_p10  +10 deg baslangic egiminden toparlanma
%     toparlanma_m10  -10 deg baslangic egiminden toparlanma
%     ileri_1m        1 m ileri, 3 s dur
%     geri_1m         1 m geri, 3 s dur
%     ileri_05m       eldiven 'ileri' komutu, 0.5 m
%     geri_05m        eldiven 'geri' komutu, 0.5 m
%     sola_90         eldiven 'sola don' komutu, 90 deg
%     saga_90         eldiven 'saga don' komutu, 90 deg
%     itme            durururken govdeye 2 N x 0.1 s itme
%     kare_1m         1 m kenarli kare: git-don-git-don...
%     rota_S          S seklinde egrisel rota (spline)
%     gorev           butunlesik gorev: bekle, 1 m git, don, 0.5 m, bekle, istasyona yanas
%     ozel            'waypoints' veya 'segments' ile kendi rotaniz
%
%   Ek secenekler (her senaryoya uygulanir):
%     'kutu_g', 100      ilac kutusu kutlesi (denetleyici nominal 35 g ile kalir)
%     'Vbatt', 9.6       batarya gerilimi (3S: dolu 12.6, yukte ~10.8, bos ~9.6)
%     'imu_bias', 1.0    IMU montaj/kalibrasyon hatasi [deg]
%     'gurultu', false   sensor gurultusunu kapat
%     'vmax', 0.25       rota hizi [m/s]
%
%   S.REF satirlari: [t X Y psi v w]

o = struct('kutu_g', 35, 'Vbatt', 10.8, 'imu_bias', 0.0, 'gyro_z_bias', 0.3, ...
           'gurultu', true, 'vmax', 0.25, 'amax', 0.4, 'waypoints', [], 'segments', {{}}, ...
           'th0', 0, 'push', [0 0 0 0.15], 'Tson', 3);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end

S.name = name; S.th0_deg = o.th0; S.dock = []; S.check = struct('type', 'yok');
pose0 = [0 0 0];

switch lower(name)
    case 'statik'
        segs = {{'bekle', 30}};
        if o.imu_bias == 0, o.imu_bias = 0.5; end
        S.label = '30 s statik denge';
        S.check = struct('type', 'denge', 'T', 30);
    case 'toparlanma_p10'
        segs = {{'bekle', 10}}; o.th0 = 10;
        S.label = '+10 deg egimden toparlanma';
        S.check = struct('type', 'toparlanma', 'T', 10);
    case 'toparlanma_m10'
        segs = {{'bekle', 10}}; o.th0 = -10;
        S.label = '-10 deg egimden toparlanma';
        S.check = struct('type', 'toparlanma', 'T', 10);
    case 'ileri_1m'
        segs = {{'bekle', 1}, {'git', 1.0}, {'bekle', o.Tson}};
        S.label = '1 m ileri, 3 s dur';
        S.check = struct('type', 'mesafe', 'hedef', 1.0, 'min', 0.8, 'max', 1.2, 'Tdur', 3);
    case 'geri_1m'
        segs = {{'bekle', 1}, {'git', -1.0}, {'bekle', o.Tson}};
        S.label = '1 m geri, 3 s dur';
        S.check = struct('type', 'mesafe', 'hedef', -1.0, 'min', -1.2, 'max', -0.8, 'Tdur', 3);
    case 'ileri_05m'
        segs = {{'bekle', 1}, {'git', 0.5}, {'bekle', 2}};
        S.label = 'Eldiven: ileri (0.5 m)';
        S.check = struct('type', 'mesafe', 'hedef', 0.5, 'min', 0.4, 'max', 0.6, 'Tdur', 2);
    case 'geri_05m'
        segs = {{'bekle', 1}, {'git', -0.5}, {'bekle', 2}};
        S.label = 'Eldiven: geri (0.5 m)';
        S.check = struct('type', 'mesafe', 'hedef', -0.5, 'min', -0.6, 'max', -0.4, 'Tdur', 2);
    case 'sola_90'
        segs = {{'bekle', 1}, {'don', 90}, {'bekle', 2}};
        S.label = 'Eldiven: sola don (90 deg)';
        S.check = struct('type', 'donus', 'hedef', 90, 'tol', 10);
    case 'saga_90'
        segs = {{'bekle', 1}, {'don', -90}, {'bekle', 2}};
        S.label = 'Eldiven: saga don (90 deg)';
        S.check = struct('type', 'donus', 'hedef', -90, 'tol', 10);
    case 'itme'
        segs = {{'bekle', 6}};
        o.push = [2.0, 2.0, 0.10, 0.15];   % t=2 s, 2 N, 0.1 s, 15 cm yukseklik
        S.label = 'Itme bozucusu (2 N, 0.1 s)';
        S.check = struct('type', 'denge', 'T', 6);
    case 'kare_1m'
        segs = {{'bekle', 1}};
        for k = 1:4
            segs = [segs, {{'git', 1.0}, {'don', 90}}]; %#ok<AGROW>
        end
        segs = [segs, {{'bekle', 2}}];
        S.label = '1 m kenarli kare';
        S.check = struct('type', 'rota', 'tol', 0.10);
    case 'rota_s'
        wp = [0 0; 0.5 0; 1.0 0.35; 1.5 0.35; 2.0 0; 2.4 0];
        segs = {{'bekle', 1}, {'rota', wp}, {'bekle', 2}};
        S.label = 'S rotasi (spline takibi)';
        S.check = struct('type', 'rota', 'tol', 0.05);
    case 'gorev'
        % istasyon (0,1.2), robot -x yonune bakarak yanasir
        wp = [1.0 0.5; 1.0 0.85; 0.75 1.15; 0.40 1.20];
        segs = {{'bekle', 5}, {'git', 1.0}, {'don', 90}, {'git', 0.5}, {'bekle', 5}, ...
                {'rota', wp}, {'don_mutlak', 180}, {'yanas', 0.34}, {'bekle', 3}};
        S.label = 'Butunlesik gorev + istasyona yanasma';
        S.dock = [0.0 1.20 pi];        % istasyon on yuzu x = 0.0
        S.check = struct('type', 'yanasma', 'hedef', [0.06 1.20], 'tol', 0.03);
    case 'ozel'
        if ~isempty(o.segments)
            segs = o.segments;
        elseif ~isempty(o.waypoints)
            segs = {{'bekle', 1}, {'rota', o.waypoints}, {'bekle', 2}};
            pose0 = [o.waypoints(1,:) 0];
        else
            error('ozel senaryo icin ''waypoints'' veya ''segments'' verin.');
        end
        S.label = 'Ozel rota';
        S.check = struct('type', 'rota', 'tol', 0.05);
    otherwise
        error('Bilinmeyen senaryo: %s (help make_scenario)', name);
end

S.REF = build_reference(segs, pose0, o);
S.Tend = S.REF(end,1);
S.z0 = [0; 0; deg2rad(o.th0); 0; S.REF(1,4); 0; S.REF(1,2); S.REF(1,3)];
S.push = o.push;
S.imu_bias_deg = o.imu_bias;
S.gz_bias_dps = o.gyro_z_bias;
S.noise = o.gurultu;
S.kutu_g = o.kutu_g;
S.Vbatt = o.Vbatt;
S.segments = segs;
end

%% ======================================================================
function REF = build_reference(segs, pose, o)
dt = 0.01;
REF = [0 pose 0 0];
for k = 1:numel(segs)
    sg = segs{k};
    switch sg{1}
        case 'bekle'
            tt = (dt:dt:sg{2}).';
            R = [tt, repmat([pose 0 0], numel(tt), 1)];
        case 'git'
            R = seg_line(sg{2}, o.vmax, o.amax, pose, dt);
        case 'yanas'
            R = seg_line(sg{2}, 0.08, 0.10, pose, dt);
        case 'don'
            R = seg_turn(deg2rad(sg{2}), pose, dt);
        case 'don_mutlak'
            dpsi = atan2(sin(deg2rad(sg{2}) - pose(3)), cos(deg2rad(sg{2}) - pose(3)));
            R = seg_turn(dpsi, pose, dt);
        case 'rota'
            wp = sg{2};
            if norm(wp(1,:) - pose(1:2)) > 1e-6
                wp = [pose(1:2); wp];
            end
            [Rp, psi_start] = seg_path(wp, o.vmax, o.amax, dt);
            % once rota baslangic yonune don
            dpsi = atan2(sin(psi_start - pose(3)), cos(psi_start - pose(3)));
            if abs(dpsi) > deg2rad(1)
                Rt = seg_turn(dpsi, pose, dt);
                REF = [REF; Rt(:,1) + REF(end,1), Rt(:,2:end)]; %#ok<AGROW>
                pose = REF(end, 2:4);
            end
            % sapma acisini mevcut acidan surekli devam ettir
            Rp(:,4) = Rp(:,4) - Rp(1,4) + pose(3);
            R = Rp;
        otherwise
            error('Bilinmeyen parca: %s', sg{1});
    end
    if isempty(R), continue, end
    R(:,1) = R(:,1) + REF(end,1);
    REF = [REF; R]; %#ok<AGROW>
    pose = REF(end, 2:4);
end
end

function R = seg_line(dist, vmax, amax, pose, dt)
L = abs(dist); sgn = sign(dist);
ta = vmax/amax; vp = vmax;
if L < vmax*ta
    ta = sqrt(L/amax); vp = amax*ta;
end
tc = (L - vp*ta)/vp; T = 2*ta + tc;
tt = (dt:dt:ceil(T/dt)*dt).';
s = zeros(size(tt)); v = s;
for i = 1:numel(tt)
    q = tt(i);
    if q < ta
        s(i) = 0.5*amax*q^2;                 v(i) = amax*q;
    elseif q < ta + tc
        s(i) = 0.5*amax*ta^2 + vp*(q - ta);  v(i) = vp;
    elseif q < T
        p = q - ta - tc;
        s(i) = 0.5*amax*ta^2 + vp*tc + vp*p - 0.5*amax*p^2;  v(i) = vp - amax*p;
    else
        s(i) = L; v(i) = 0;
    end
end
R = [tt, pose(1) + sgn*s*cos(pose(3)), pose(2) + sgn*s*sin(pose(3)), ...
     repmat(pose(3), numel(tt), 1), sgn*v, zeros(numel(tt), 1)];
end

function R = seg_turn(dpsi, pose, dt)
T = max(1.0, 1.5*abs(dpsi)/1.6);            % tepe donus hizi ~1.6 rad/s
tt = (dt:dt:ceil(T/dt)*dt).';
sN = min(tt/T, 1);
psi = pose(3) + dpsi*(3*sN.^2 - 2*sN.^3);
w = dpsi*(6*sN - 6*sN.^2)/T;
R = [tt, repmat(pose(1:2), numel(tt), 1), psi, zeros(numel(tt), 1), w];
end

function [R, psi_start] = seg_path(wp, vmax, amax, dt)
% kubik spline (yay uzunluguna gore), egrilik sinirli hiz profili
ch = [0; cumsum(sqrt(sum(diff(wp).^2, 2)))];
ppx = spline(ch, wp(:,1)); ppy = spline(ch, wp(:,2));
u = linspace(0, ch(end), 4000).';
xs = ppval(ppx, u); ys = ppval(ppy, u);
sa = [0; cumsum(sqrt(diff(xs).^2 + diff(ys).^2))];
ds = 0.005;
s = (0:ds:sa(end)).'; if s(end) < sa(end), s = [s; sa(end)]; end
xs = interp1(sa, xs, s); ys = interp1(sa, ys, s);
dx = gradient(xs, s); dy = gradient(ys, s);
psi = unwrap(atan2(dy, dx));
kap = gradient(psi, s);
alat = 0.5; wlim = 1.2;
vlim = min(vmax, min(sqrt(alat./max(abs(kap), 1e-6)), wlim./max(abs(kap), 1e-6)));
n = numel(s); v = vlim; v(1) = 0; v(end) = 0;
for i = 1:n-1                                % ileri gecis (ivme siniri)
    v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*amax*(s(i+1) - s(i))));
end
for i = n-1:-1:1                             % geri gecis (yavaslama siniri)
    v(i) = min(v(i), sqrt(v(i+1)^2 + 2*amax*(s(i+1) - s(i))));
end
dtv = 2*diff(s)./max(v(1:end-1) + v(2:end), 1e-6);
tp = [0; cumsum(dtv)];
tt = (dt:dt:ceil(tp(end)/dt)*dt).';
tt(tt > tp(end)) = tp(end);
Xr = interp1(tp, xs, tt); Yr = interp1(tp, ys, tt);
Pr = interp1(tp, psi, tt); Vr = interp1(tp, v, tt); Kr = interp1(tp, kap, tt);
R = [tt, Xr, Yr, Pr, Vr, Kr.*Vr];
psi_start = psi(1);
end
