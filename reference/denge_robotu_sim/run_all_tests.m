function T = run_all_tests(varargin)
%RUN_ALL_TESTS  Butun manevralari animasyonsuz kosar, gecti/kaldi tablosu verir.
%   T = run_all_tests
%   T = run_all_tests('motor', 'matlab')     % Simulink'siz
%   T = run_all_tests('kutu_g', 100)          % tum testler 100 g kutu ile

names = {'statik', 'toparlanma_p10', 'toparlanma_m10', 'ileri_1m', 'geri_1m', ...
         'ileri_05m', 'geri_05m', 'sola_90', 'saga_90', 'itme', 'kare_1m', 'rota_S', 'gorev'};
res = cell(numel(names), 4);
for i = 1:numel(names)
    R = run_scenario(names{i}, 'animasyon', false, 'grafik', false, varargin{:});
    res(i,:) = {names{i}, R.S.label, R.passed, R.verdict_text};
end
T = cell2table(res, 'VariableNames', {'Senaryo', 'Aciklama', 'Gecti', 'Sonuc'});
fprintf('\n===== OZET: %d / %d test gecti =====\n', sum([res{:,3}]), numel(names));
disp(T(:, {'Senaryo', 'Gecti', 'Sonuc'}));
end
