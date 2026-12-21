function R = run_scenario(name, varargin)
%RUN_SCENARIO  Bir manevrayi Simulink'te kosar, test eder, cizer ve 3B canlandirir.
%
%   R = run_scenario('ileri_1m')
%   R = run_scenario('rota_S', 'hiz', 2)                 % animasyon 2x hizli
%   R = run_scenario('gorev', 'video', 'gorev.mp4')      % videoya kaydet
%   R = run_scenario('ileri_1m', 'kutu_g', 100)          % 100 g ilac kutusu
%   R = run_scenario('statik', 'imu_bias', 1.0)          % 1 deg IMU hatasi
%   R = run_scenario('ozel', 'waypoints', [0 0; 0.6 0; 1 0.5; 1.6 0.5])
%   R = run_scenario('sola_90', 'motor', 'matlab')       % Simulink'siz (yalniz MATLAB)
%   R = run_scenario('ileri_1m', 'animasyon', false)
%
%   Son sonuc her zaman calisma alaninda 'R' adiyla durur; animasyonu
%   yeniden acmak icin: animate_robot3d   (veya animate_robot3d(R))
%
%   Senaryo listesi: help make_scenario
%
%   Secenekler:
%     'motor'      'simulink' (varsayilan) | 'matlab'
%     'animasyon'  true | false
%     'grafik'     true | false
%     'hiz'        animasyon hiz carpani (1 = gercek zaman)
%     'video'      '' | 'dosya.mp4'
%     'kamera'     'sabit' | 'takip'
%   Diger secenekler make_scenario'ya gecer (kutu_g, Vbatt, imu_bias, gurultu, vmax, ...)

o = struct('motor', 'simulink', 'animasyon', true, 'grafik', true, 'hiz', 1, ...
           'video', '', 'kamera', 'sabit', 'sessiz', false);
scn_args = {};
for k = 1:2:numel(varargin)
    if isfield(o, varargin{k})
        o.(varargin{k}) = varargin{k+1};
    else
        scn_args = [scn_args, varargin(k:k+1)]; %#ok<AGROW>
    end
end

%% senaryo, parametreler, denetleyici
S  = make_scenario(name, scn_args{:});
Pn = robot_params();                                       % denetleyicinin bildigi (nominal)
Pp = robot_params('kutu_g', S.kutu_g, 'Vbatt', S.Vbatt);   % gercek robot
C  = design_controller(Pn);
[PL, CT] = pack_for_sim(Pp, Pn, C, S);
if ~o.sessiz
    fprintf('\n>> %s  (%.1f s)\n', S.label, S.Tend);
end

%% simulasyon
switch lower(o.motor)
    case 'simulink'
        mdl = 'denge_robotu';
        if ~exist([mdl '.slx'], 'file'), build_balance_model(mdl); end
        assignin('base', 'PL', PL);  assignin('base', 'CT', CT);
        assignin('base', 'REF', S.REF);  assignin('base', 'Z0', S.z0);
        assignin('base', 'Ts', CT.Ts);   assignin('base', 'Tlog', 0.01);
        load_system(mdl);
        out = sim(mdl, 'StopTime', num2str(S.Tend));
        lz = getlog(out, 'log_z'); lp = getlog(out, 'log_p'); lc = getlog(out, 'log_c');
        R.t = lz.time;  R.z = squeeze2(lz.signals.values);
        R.aux = squeeze2(lp.signals.values);
        R.tc = lc.time; R.dbg = squeeze2(lc.signals.values);
    case 'matlab'
        [R.t, R.z, R.aux, R.tc, R.dbg] = sim_matlab(PL, CT, S);
    otherwise
        error('motor: ''simulink'' veya ''matlab''');
end
R.S = S; R.P = Pp; R.C = C; R.CT = CT;
R.fallen = any(R.dbg(:,16) > 0);
R = evaluate(R);
if ~o.sessiz, fprintf('   %s\n', R.verdict_text); end
% sonucu her zaman calisma alanina birak: 'R' degiskeni (R = ... yazilmasa da)
assignin('base', 'R', R);
if o.grafik, plot_results(R); end
if o.animasyon
    animate_robot3d(R, 'hiz', o.hiz, 'video', o.video, 'kamera', o.kamera);
end
end

%% ======================================================================
function v = getlog(out, name)
if isa(out, 'Simulink.SimulationOutput')
    v = out.get(name);
else
    v = evalin('base', name);
end
end

function A = squeeze2(A)
% To Workspace bazen [n x 1 x N] verir
if ndims(A) == 3
    A = permute(A, [3 1 2]);
end
end

function [t, Z, AUX, tc, DBG] = sim_matlab(PL, CT, S)
% Simulink olmadan ayni modeli kosar: RK4 0.5 ms, denetleyici Ts, 1 ornek gecikme
clear controller_step
dt = 5e-4; nsub = round(CT.Ts/dt); N = floor(S.Tend/CT.Ts);
z = S.z0; u = [0; 0]; ud = [0; 0];
Z = zeros(N, 8); AUX = zeros(N, 4); DBG = zeros(N, 16); t = (0:N-1).'*CT.Ts;
for k = 1:N
    tk = t(k);
    [un, dbg, stop] = controller_step(z, tk, CT, S.REF);
    u = ud; ud = un;                         % hesap gecikmesi (Unit Delay)
    Z(k,:) = z.'; DBG(k,:) = dbg.';
    [~, aux] = plant_dyn(z, u, tk, PL); AUX(k,:) = aux.';
    for j = 1:nsub
        tt = tk + (j-1)*dt;
        k1 = plant_dyn(z, u, tt, PL);
        k2 = plant_dyn(z + dt/2*k1, u, tt + dt/2, PL);
        k3 = plant_dyn(z + dt/2*k2, u, tt + dt/2, PL);
        k4 = plant_dyn(z + dt*k3, u, tt + dt, PL);
        z = z + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    if stop
        Z = Z(1:k,:); AUX = AUX(1:k,:); DBG = DBG(1:k,:); t = t(1:k); break
    end
end
tc = t;
end

function R = evaluate(R)
% sartname olcutlerine gore gecti/kaldi
t = R.t; z = R.z; S = R.S; ck = S.check;
th = rad2deg(z(:,3)); x = z(:,1); psi = rad2deg(z(:,5) - S.z0(5));
R.metrics = struct();
R.metrics.max_th_deg = max(abs(th));
R.metrics.max_akim_A = max(max(abs(R.aux(:,1:2))));
R.metrics.doymada_gecen_sure_s = sum(abs(R.dbg(:,14)) > (R.CT.Vbatt - R.CT.Vdrop)) * R.CT.Ts;
ok = ~R.fallen; txt = '';
switch ck.type
    case 'denge'
        txt = sprintf('%.0f s dengede, max egim %.2f deg, konum salinimi %.1f cm', ...
            t(end), R.metrics.max_th_deg, 100*(max(x) - min(x)));
        ok = ok && t(end) >= ck.T - 0.05;
    case 'toparlanma'
        bad = find(abs(th) > 1, 1, 'last');
        if isempty(bad), tr = 0; elseif bad == numel(t), tr = inf; else, tr = t(bad+1); end
        R.metrics.toparlanma_s = tr;
        txt = sprintf('+-1 deg icine %.2f s''de girdi (sinir %d s), kayma %.1f cm', tr, ck.T, 100*max(abs(x)));
        ok = ok && tr <= ck.T;
    case 'mesafe'
        xf = x(end); R.metrics.son_konum_m = xf;
        % durus: hareket bittikten 1 s sonra, kalan surede konum 1 cm'den az degismeli
        last = t >= t(end) - ck.Tdur + 1.0;
        kay = max(x(last)) - min(x(last));
        R.metrics.durus_kayma_m = kay;
        R.metrics.asma_m = max(abs(x)) - abs(ck.hedef);
        txt = sprintf('son konum %.3f m (aralik %.1f..%.1f), asma %.1f cm, durusta kayma %.1f cm, max egim %.1f deg', ...
            xf, ck.min, ck.max, 100*R.metrics.asma_m, 100*kay, R.metrics.max_th_deg);
        ok = ok && xf >= ck.min && xf <= ck.max && kay < 0.01;
    case 'donus'
        pf = psi(end); R.metrics.son_aci_deg = pf;
        txt = sprintf('son aci %.1f deg (hedef %d +-%d), yerinden kayma %.1f cm', ...
            pf, ck.hedef, ck.tol, 100*hypot(z(end,7) - S.z0(7), z(end,8) - S.z0(8)));
        ok = ok && abs(pf - ck.hedef) <= ck.tol;
    case {'rota', 'yanasma'}
        Xr = interp1(R.tc, R.dbg(:,5), t, 'linear', 'extrap');
        Yr = interp1(R.tc, R.dbg(:,6), t, 'linear', 'extrap');
        e = hypot(z(:,7) - Xr, z(:,8) - Yr);
        R.metrics.rota_hata_max_m = max(e);
        R.metrics.rota_hata_rms_m = sqrt(mean(e.^2));
        ef = hypot(z(end,7) - S.REF(end,2), z(end,8) - S.REF(end,3));
        R.metrics.son_konum_hata_m = ef;
        txt = sprintf('rota hatasi max %.1f cm, rms %.1f cm; son konum hatasi %.1f cm', ...
            100*max(e), 100*R.metrics.rota_hata_rms_m, 100*ef);
        if strcmp(ck.type, 'yanasma')
            ed = hypot(z(end,7) - ck.hedef(1), z(end,8) - ck.hedef(2));
            R.metrics.istasyon_hata_m = ed;
            txt = sprintf('%s; istasyon hatasi %.1f cm (sinir %.0f cm)', txt, 100*ed, 100*ck.tol);
            ok = ok && ed <= ck.tol;
        else
            ok = ok && ef <= ck.tol;
        end
end
if R.fallen, txt = ['DUSTU! ' txt]; end
R.passed = ok;
if ok, R.verdict_text = ['GECTI  - ' txt]; else, R.verdict_text = ['KALDI  - ' txt]; end
end

function plot_results(R)
t = R.t; z = R.z; S = R.S; tc = R.tc; dbg = R.dbg;
figure('Name', ['Sonuclar: ' S.label], 'Color', 'w', 'Position', [80 80 1100 700]);
subplot(3,2,1);
plot(t, rad2deg(z(:,3)), 'LineWidth', 1.2); hold on;
plot(tc, rad2deg(dbg(:,8)), ':', 'Color', [0.5 0.5 0.5]);
yline(0, 'k:'); grid on; ylabel('egim \theta [deg]');
legend('gercek', 'IMU kestirimi', 'Location', 'best'); title(S.label);
subplot(3,2,3);
plot(t, z(:,1), 'LineWidth', 1.2); hold on; plot(tc, dbg(:,1), '--');
grid on; ylabel('yol x [m]'); legend('gercek', 's_{ref}', 'Location', 'best');
subplot(3,2,5);
plot(t, z(:,2), 'LineWidth', 1.2); hold on; plot(tc, dbg(:,2), '--');
grid on; ylabel('hiz [m/s]'); xlabel('t [s]'); legend('gercek', 'v_{cmd}', 'Location', 'best');
subplot(3,2,2);
plot(t, rad2deg(z(:,5)), 'LineWidth', 1.2); hold on; plot(tc, rad2deg(dbg(:,7)), '--');
grid on; ylabel('sapma \psi [deg]'); legend('gercek', 'referans', 'Location', 'best');
subplot(3,2,4);
plot(t, R.aux(:,1), t, R.aux(:,2)); grid on; ylabel('motor akimi [A]');
legend('sol', 'sag', 'Location', 'best');
subplot(3,2,6);
plot(S.REF(:,2), S.REF(:,3), 'k--'); hold on;
plot(z(:,7), z(:,8), 'LineWidth', 1.4);
plot(dbg(:,11), dbg(:,12), ':', 'Color', [0.85 0.33 0.1]);
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
legend('referans', 'gercek', 'odometri kestirimi', 'Location', 'best');
sgtitle(R.verdict_text, 'FontSize', 10);
end
