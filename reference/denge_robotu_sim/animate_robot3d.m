function animate_robot3d(R, varargin)
%ANIMATE_ROBOT3D  Simulasyon sonucunu 3B canlandirir (yalniz temel MATLAB grafikleri).
%
%   animate_robot3d                         son run_scenario sonucunu acar
%   animate_robot3d(R)                      R = run_scenario(...) ciktisi
%   animate_robot3d('kamera', 'takip')      son sonuc, takip kamerasi
%   animate_robot3d(R, 'hiz', 2)            2x hizli oynat
%   animate_robot3d(R, 'kamera', 'takip')   kamera robotu izler
%   animate_robot3d(R, 'video', 'a.mp4')    MP4 olarak kaydet
%
%   Pencere altindaki kontroller (simulasyonu yeniden kosturmaz):
%     Bastan oynat (R tusu), Duraklat/Devam (bosluk), hiz secimi,
%     zaman cubugu (surukle), sol/sag ok: 0.5 s geri/ileri.
%   Pencereyi kapattiktan sonra tekrar izlemek icin: animate_robot3d(R)
%
%   Govde, robot_params.m'deki parca tablosundan cizilir (kutu/silindir):
%   gri tahrik, krem sasi, yesil elektronik, mavi batarya, turuncu yuk,
%   sari istasyon arayuzu. Kirmizi kure = govde agirlik merkezi.

if nargin < 1 || ischar(R) || isstring(R)
    % R verilmediyse son run_scenario sonucunu calisma alanindan al
    if nargin >= 1, varargin = [{R}, varargin]; end
    if ~evalin('base', 'exist(''R'', ''var'')')
        error('Once bir senaryo calistirin, ornek: run_scenario(''gorev'')');
    end
    R = evalin('base', 'R');
end
o = struct('hiz', 1, 'video', '', 'kamera', 'sabit', 'fps', 30);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end

P = R.P; S = R.S; t = R.t; z = R.z;
r = P.r; d = P.d;

fig = figure('Name', ['3B: ' S.label], 'Color', 'w', 'Position', [120 60 1000 720]);
ax = axes('Parent', fig); hold(ax, 'on'); axis(ax, 'equal');
xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]'); zlabel(ax, 'Z [m]');

% ---------------------------------------------------------------- sahne
xs = [S.REF(:,2); z(:,7)]; ys = [S.REF(:,3); z(:,8)];
if ~isempty(S.dock), xs = [xs; S.dock(1)]; ys = [ys; S.dock(2)]; end
pad = 0.35;
lim = [min(xs)-pad, max(xs)+pad, min(ys)-pad, max(ys)+pad];
patch(ax, lim([1 2 2 1]), lim([3 3 4 4]), [0 0 0 0], [0.93 0.93 0.91], 'EdgeColor', 'none');
g = 0.1;
for gx = ceil(lim(1)/g)*g : g : lim(2)
    plot3(ax, [gx gx], lim(3:4), [1 1]*1e-4, 'Color', [0.82 0.82 0.8]);
end
for gy = ceil(lim(3)/g)*g : g : lim(4)
    plot3(ax, lim(1:2), [gy gy], [1 1]*1e-4, 'Color', [0.82 0.82 0.8]);
end
plot3(ax, S.REF(:,2), S.REF(:,3), 2e-4*ones(size(S.REF,1),1), '--', 'Color', [0.2 0.2 0.2], 'LineWidth', 1);
trace = plot3(ax, z(1,7), z(1,8), 3e-4, '-', 'Color', [0.0 0.45 0.85], 'LineWidth', 2);
if ~isempty(S.dock), draw_dock(ax, S.dock); end

% ---------------------------------------------------------------- robot
hBase = hgtransform('Parent', ax);
hBody = hgtransform('Parent', hBase);
cols = containers.Map({'tahrik','sasi','elektronik','enerji','yuk','istasyon'}, ...
    {[0.45 0.45 0.48], [0.93 0.90 0.82], [0.20 0.62 0.35], [0.20 0.40 0.80], [0.95 0.55 0.15], [0.95 0.80 0.15]});
for i = 1:numel(P.parts)
    pa = P.parts(i);
    if pa.m <= 0, continue, end
    if strcmp(pa.name, 'Kablolar (dagitik)') || strcmp(pa.name, 'Konnektorler, pin header')
        continue    % dagitik kutleler cizilmez
    end
    c = cols(pa.group);
    switch pa.shape
        case 'box', draw_box(hBody, pa.pos, pa.dims, c);
        case 'cyl', draw_cyl(hBody, pa.pos, pa.dims(1), pa.dims(2), pa.dims(3), c);
    end
end
[sx, sy, sz] = sphere(12); rc = 0.006;
surf(rc*sx + P.body.cg(1), rc*sy + P.body.cg(2), rc*sz + P.body.cg(3), ...
    'Parent', hBody, 'FaceColor', [0.9 0.1 0.1], 'EdgeColor', 'none');

hWL = hgtransform('Parent', hBase);
hWR = hgtransform('Parent', hBase);
draw_wheel(hWL, r, P.wheel.w); draw_wheel(hWR, r, P.wheel.w);

view(ax, 35, 22);
axis(ax, [lim, 0, 0.35]);
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
hTxt = title(ax, '', 'FontSize', 11, 'FontWeight', 'normal');

% ---------------------------------------------------------------- oynatma
N = numel(t);
hizlar = [0.25 0.5 1 2 4];
[~, iHiz] = min(abs(hizlar - o.hiz));
tplay = t(1); playing = true; speed = hizlar(iHiz); lastTic = tic;

% video istenirse once bir kez kaydet (bloklayan dongu)
if ~isempty(o.video)
    vw = VideoWriter(o.video, 'MPEG-4'); vw.FrameRate = o.fps; open(vw);
    for tq = t(1) : speed/o.fps : t(end)
        if ~ishandle(fig), break, end
        draw_frame(tq); drawnow;
        writeVideo(vw, getframe(fig));
    end
    close(vw); fprintf('Video kaydedildi: %s\n', o.video);
    if ~ishandle(fig), return, end
    tplay = t(1);
end

% kontroller: [Bastan oynat] [Duraklat/Devam] [hiz] [zaman cubugu]
set(ax, 'Position', [0.06 0.13 0.90 0.80]);
uicontrol(fig, 'Style', 'pushbutton', 'String', 'Bastan oynat (R)', 'Units', 'normalized', ...
    'Position', [0.01 0.015 0.13 0.05], 'Callback', @(~,~) restart());
btnPause = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Duraklat (bosluk)', 'Units', 'normalized', ...
    'Position', [0.15 0.015 0.13 0.05], 'Callback', @(~,~) toggle_pause());
uicontrol(fig, 'Style', 'popupmenu', 'String', {'0.25x', '0.5x', '1x', '2x', '4x'}, 'Value', iHiz, ...
    'Units', 'normalized', 'Position', [0.29 0.02 0.08 0.04], 'Callback', @(src,~) set_speed(src));
sld = uicontrol(fig, 'Style', 'slider', 'Min', t(1), 'Max', t(end), 'Value', t(1), ...
    'Units', 'normalized', 'Position', [0.39 0.022 0.59 0.035], 'Callback', @(src,~) scrub(src));
set(fig, 'KeyPressFcn', @key_press);

% zamanlayici: komut satiri serbest kalir, pencere kapaninca durur
tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', round(1000/o.fps)/1000, ...
    'BusyMode', 'drop', 'TimerFcn', @(~,~) tick());
set(fig, 'CloseRequestFcn', @(~,~) close_fig());
draw_frame(tplay);
start(tmr);

    % ------------------------------------------------------------ ic fonksiyonlar
    function tick()
        if ~ishandle(fig), stop(tmr); return, end
        if ~playing, return, end
        tplay = tplay + speed*toc(lastTic);
        lastTic = tic;
        if tplay >= t(end)
            tplay = t(end); playing = false;
            set(btnPause, 'String', 'Oynat (bosluk)');
        end
        draw_frame(tplay);
        set(sld, 'Value', tplay);
        drawnow limitrate;
    end

    function restart()
        tplay = t(1); playing = true; lastTic = tic;
        set(btnPause, 'String', 'Duraklat (bosluk)');
        draw_frame(tplay); set(sld, 'Value', tplay);
    end

    function toggle_pause()
        if playing
            playing = false;
            set(btnPause, 'String', 'Devam (bosluk)');
        else
            if tplay >= t(end), tplay = t(1); end   % sondaysa bastan
            playing = true; lastTic = tic;
            set(btnPause, 'String', 'Duraklat (bosluk)');
        end
    end

    function set_speed(src)
        speed = hizlar(get(src, 'Value'));
    end

    function scrub(src)
        tplay = get(src, 'Value'); lastTic = tic;
        draw_frame(tplay);
    end

    function key_press(~, ev)
        switch ev.Key
            case 'space', toggle_pause();
            case 'r',     restart();
            case 'rightarrow', tplay = min(tplay + 0.5, t(end)); draw_frame(tplay); set(sld, 'Value', tplay);
            case 'leftarrow',  tplay = max(tplay - 0.5, t(1));   draw_frame(tplay); set(sld, 'Value', tplay);
        end
    end

    function close_fig()
        try, stop(tmr); delete(tmr); catch, end
        delete(fig);
    end

    function draw_frame(tq)
        k = find(t <= tq, 1, 'last');
        if isempty(k), k = 1; end
        k = min(k, N);
        X = z(k,7); Y = z(k,8); th = z(k,3); psi = z(k,5); x = z(k,1);
        phiL = (x - (psi - S.z0(5))*d/2) / r;
        phiR = (x + (psi - S.z0(5))*d/2) / r;
        set(hBase, 'Matrix', makehgtform('translate', [X Y r], 'zrotate', psi));
        set(hBody, 'Matrix', makehgtform('yrotate', th));
        set(hWL, 'Matrix', makehgtform('translate', [0  d/2 0], 'yrotate', phiL));
        set(hWR, 'Matrix', makehgtform('translate', [0 -d/2 0], 'yrotate', phiR));
        set(trace, 'XData', z(1:k,7), 'YData', z(1:k,8), 'ZData', 3e-4*ones(k,1));
        set(hTxt, 'String', sprintf('%s   t = %.2f s   \\theta = %+.1f\\circ   v = %+.2f m/s   \\psi = %+.0f\\circ', ...
            S.label, t(k), rad2deg(th), z(k,2), rad2deg(psi)));
        if strcmp(o.kamera, 'takip')
            camtarget(ax, [X Y 0.08]);
            campos(ax, [X - 0.9*cos(psi) + 0.5*sin(psi), Y - 0.9*sin(psi) - 0.5*cos(psi), 0.55]);
        end
    end
end

%% ======================================================================
function draw_box(parent, c, dm, col)
hx = dm(1)/2; hy = dm(2)/2; hz = dm(3)/2;
V = [-hx -hy -hz; hx -hy -hz; hx hy -hz; -hx hy -hz; ...
     -hx -hy  hz; hx -hy  hz; hx hy  hz; -hx hy  hz] + c;
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Parent', parent, 'Vertices', V, 'Faces', F, 'FaceColor', col, ...
      'EdgeColor', 0.6*col, 'FaceLighting', 'gouraud');
end

function draw_cyl(parent, c, Rr, L, axn, col)
[cx, cy, cz] = cylinder(Rr, 24);
cz = (cz - 0.5)*L;
switch axn          % silindir ekseni: 1=x, 2=y, 3=z
    case 1, Xc = cz; Yc = cx; Zc = cy;
    case 2, Xc = cx; Yc = cz; Zc = cy;
    otherwise, Xc = cx; Yc = cy; Zc = cz;
end
surf(Xc + c(1), Yc + c(2), Zc + c(3), 'Parent', parent, 'FaceColor', col, 'EdgeColor', 'none');
for e = 1:2
    patch('Parent', parent, 'XData', Xc(e,:) + c(1), 'YData', Yc(e,:) + c(2), ...
          'ZData', Zc(e,:) + c(3), 'FaceColor', 0.85*col, 'EdgeColor', 'none');
end
end

function draw_wheel(parent, r, w)
draw_cyl(parent, [0 0 0], r, w, 2, [0.15 0.15 0.15]);           % lastik
draw_cyl(parent, [0 0 0], 0.75*r, w*1.02, 2, [0.85 0.85 0.85]);  % gobek
% donusu gormek icin iki renkli kol
for a = [0 pi]
    ca = cos(a); sa = sin(a);
    col = [0.85 0.2 0.2]*(a == 0) + [0.2 0.2 0.2]*(a ~= 0);
    for sgn = [-1 1]
        patch('Parent', parent, ...
            'XData', [0.1*r*sa, 0.7*r*ca + 0.1*r*sa, 0.7*r*ca - 0.1*r*sa, -0.1*r*sa], ...
            'YData', sgn*(w*0.52)*[1 1 1 1], ...
            'ZData', [-0.1*r*ca, 0.7*r*sa - 0.1*r*ca, 0.7*r*sa + 0.1*r*ca, 0.1*r*ca], ...
            'FaceColor', col, 'EdgeColor', 'none');
    end
end
end

function draw_dock(ax, dock)
% istasyon: on yuzu dock(1:2)'de, robot dock(3) yonune bakarak yanasir
h = hgtransform('Parent', ax);
set(h, 'Matrix', makehgtform('translate', [dock(1) dock(2) 0], 'zrotate', dock(3)));
draw_box(h, [0.04 0 0.07], [0.08 0.26 0.14], [0.55 0.55 0.6]);       % govde
draw_box(h, [-0.002 0 0.05], [0.004 0.07 0.025], [0.95 0.75 0.1]);   % temas pedleri
draw_box(h, [-0.002 0 0.11], [0.004 0.03 0.015], [0.8 0.1 0.1]);     % IR verici
end
