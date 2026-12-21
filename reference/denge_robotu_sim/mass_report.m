function Tbl = mass_report(P, csvfile)
%MASS_REPORT  Parca kutle tablosunu, CG ve atalet tensorlerini yazdirir.
%   mass_report(robot_params())
%   mass_report(robot_params(), 'kutle_tablosu.csv')   % CSV'ye de yazar

if nargin < 1, P = robot_params(); end
n = numel(P.parts);
ad = {P.parts.name}.'; grup = {P.parts.group}.';
m_g = 1000*[P.parts.m].';
pos = 1000*reshape([P.parts.pos], 3, []).';
Tbl = table(ad, grup, m_g, pos(:,1), pos(:,2), pos(:,3), ...
    'VariableNames', {'Parca','Grup','Kutle_g','x_mm','y_mm','z_mm'});

fprintf('\n=== PARCA KUTLE TABLOSU (%d parca) ===\n', n);
disp(Tbl);
G = unique(grup, 'stable');
fprintf('Gruplara gore: ');
for i = 1:numel(G)
    fprintf('%s %.0f g   ', G{i}, sum(m_g(strcmp(grup, G{i}))));
end
fprintf('\n\n=== GOVDE (tekerler haric) ===\n');
fprintf('Kutle m_b           : %.4f kg\n', P.body.m);
fprintf('CG [x y z]          : %.2f  %.2f  %.2f mm  (aks orta noktasina gore)\n', 1000*P.body.cg);
fprintf('Atalet, CG etrafinda [kg m^2]:\n'); disp(P.body.I_cg);
fprintf('Atalet, aks orta noktasi etrafinda [kg m^2]:\n'); disp(P.body.I_axle);
fprintf('Asal atalet momentleri (CG): %.4e  %.4e  %.4e kg m^2\n', P.body.I_principal);
fprintf('\n=== TEKER (her biri) ===\n');
fprintf('m = %.3f kg, r = %.0f mm, I_spin = %.3e, I_cap = %.3e kg m^2\n', ...
    P.wheel.m, 1000*P.wheel.r, P.wheel.I_spin, P.wheel.I_diam);
fprintf('Yansiyan rotor ataleti Jr = Jm*N^2 = %.3e kg m^2 (esdeger kutle 2Jr/r^2 = %.2f kg)\n', ...
    P.motor.Jr, 2*P.motor.Jr/P.r^2);
fprintf('\n=== TUM ROBOT (govde + 2 teker) ===\n');
fprintf('Kutle: %.4f kg, CG: %.2f %.2f %.2f mm\n', P.total.m, 1000*P.total.cg);
fprintf('Atalet, CG etrafinda [kg m^2]:\n'); disp(P.total.I_cg);
fprintf('\n=== 2B DENGE MODELI ICIN ===\n');
fprintf('m_b = %.4f kg, l = %.2f mm, I_b = %.4e kg m^2\n', P.mb, 1000*P.l, P.Ib);
fprintf('Sapma ataleti J_yaw = %.4e kg m^2 (rotor/teker donmesi payi %.4e)\n', P.Jyaw, P.Jyaw_rotor_payi);
fprintf('Motor: R=%.2f ohm, Ke=%.3f V s/rad, Kt=%.3f N m/A, tau_f=%.3f N m, olu bolge %.2f V, %d sayim/tur\n', ...
    P.motor.R, P.motor.Ke, P.motor.Kt, P.motor.tau_f, P.motor.V_deadband, round(P.motor.cpr));
if nargin > 1 && ~isempty(csvfile)
    writetable(Tbl, csvfile);
    fprintf('Tablo yazildi: %s\n', csvfile);
end
end
