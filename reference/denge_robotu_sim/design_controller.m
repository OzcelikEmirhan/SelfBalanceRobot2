function C = design_controller(P, varargin)
%DESIGN_CONTROLLER  Ayrik LQR (denge) + PID (sapma) + yol takip kazanclari.
%   C = design_controller(P)
%   C = design_controller(P, 'qth', 3, 'Ts', 0.004)
%
%   Arac kutusu gerektirmez: ZOH ayriklastirma expm ile, ayrik Riccati
%   denklemi iterasyonla cozulur (dlqr ile ayni sonucu verir).
%
%   Durum z = [x; xd; th; thd],  giris u = her iki motora ayni gerilim [V]
%   u = -K*(z - z_ref)

o = struct('Ts', P.sensor.Ts, ...
           'qx', 0.10, 'qv', 0.25, 'qth', 4, 'qthd', 60, ...   % Bryson: izin verilen en buyuk degerler (m, m/s, deg, deg/s)
           'umax', P.elec.Vbatt - P.elec.Vdrop, ...
           'wn_yaw', 15, 'zeta_yaw', 1.0, ...                   % sapma dongusu
           'kx', 1.5, 'ky', 10, 'kpsi', 3, ...                  % Kanayama yol takip kazanclari
           'amax', 0.4, 'vmax', 0.30, 'wmax', 2.0, ...           % komut sinirlari
           'tau_ff', 0.15);                                     % ileri besleme ivme suzgeci [s]
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end

[A, B] = wip_linear(P);
[Ad, Bd] = c2d_zoh(A, B, o.Ts);
Q  = diag(1 ./ [o.qx, o.qv, deg2rad(o.qth), deg2rad(o.qthd)].^2);
Rr = 1 / o.umax^2;
[K, S] = dlqr_iter(Ad, Bd, Q, Rr);

% sapma: psi_dd = b*Delta - a*psi_d   (Delta: sag/sol gerilim farkinin yarisi)
mt = P.motor; r = P.r; d = P.d;
b = (d/(2*r*P.Jyaw)) * (mt.Kt/mt.R) * 2;
a = (d/(2*r*P.Jyaw)) * (mt.Kt/mt.R) * mt.Ke * d / r;
Kp = o.wn_yaw^2 / b;
Kd = max((2*o.zeta_yaw*o.wn_yaw - a) / b, 0);
Ki = 2 * Kp;        % kucuk integral: surtunmeden kalan sapma hatasini kapatir

% ileri besleme: sabit hiz v ve ivme a icin denge egimi ve gerilimi
%   xdd = A22 v + A23 th + B2 u = a,   thdd = A42 v + A43 th + B4 u = 0
%   [th_ff; u_ff] = FF * [v; a]
C.FF = [A(2,3) B(2); A(4,3) B(4)] \ [-A(2,2) 1; -A(4,2) 0];

C.A = A; C.B = B; C.Ad = Ad; C.Bd = Bd; C.Q = Q; C.R = Rr; C.S = S;
C.K = K;
C.poles_ol = eig(A);
C.poles_cl_z = eig(Ad - Bd*K);
C.poles_cl_s = log(C.poles_cl_z) / o.Ts;
C.yaw = struct('a', a, 'b', b, 'Kp', Kp, 'Kd', Kd, 'Ki', Ki);
C.o = o;
end

%% ======================================================================
function [A, B] = wip_linear(P)
% theta = 0 etrafinda dogrusallastirilmis tekerlekli ters sarkac
mt = P.motor; r = P.r;
M = [P.mb + 2*P.mw + 2*(P.Iw + P.Jr)/r^2,  P.mb*P.l - 2*P.Jr/r;
     P.mb*P.l - 2*P.Jr/r,                  P.Ib + P.mb*P.l^2 + 2*P.Jr];
c  = 2*mt.Kt/mt.R;           % tau = c*u - cv*(xd/r - thd)
cv = c*mt.Ke;
Fz = [0, -cv/r^2, 0,            cv/r;
      0,  cv/r,   P.mb*P.g*P.l, -cv];
Fu = [c/r; -c];
acc  = M \ Fz;
accu = M \ Fu;
A = [0 1 0 0; acc(1,:); 0 0 0 1; acc(2,:)];
B = [0; accu(1); 0; accu(2)];
end

function [Ad, Bd] = c2d_zoh(A, B, Ts)
n = size(A,1); m = size(B,2);
E = expm([A B; zeros(m, n+m)] * Ts);
Ad = E(1:n, 1:n); Bd = E(1:n, n+1:n+m);
end

function [K, S] = dlqr_iter(A, B, Q, R)
S = Q;
for it = 1:20000
    K  = (R + B.'*S*B) \ (B.'*S*A);
    Sn = Q + A.'*S*(A - B*K);
    if norm(Sn - S, 'fro') < 1e-10 * max(1, norm(S, 'fro'))
        S = Sn; break
    end
    S = Sn;
end
K = (R + B.'*S*B) \ (B.'*S*A);
end
