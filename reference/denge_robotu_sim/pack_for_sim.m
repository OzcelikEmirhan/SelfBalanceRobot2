function [PL, CT] = pack_for_sim(Pplant, Pctrl, C, S)
%PACK_FOR_SIM  Simulink MATLAB Function bloklari icin yalniz sayisal alanli yapilar.
%   Pplant : bitkinin (gercek robotun) parametreleri  -> PL
%   Pctrl  : denetleyicinin bildigi nominal parametreler + C (design_controller) -> CT
%   S      : senaryo (make_scenario)

m = Pplant.motor;
PL.mb = Pplant.mb;  PL.l = Pplant.l;  PL.Ib = Pplant.Ib;
PL.mw = Pplant.mw;  PL.r = Pplant.r;  PL.Iw = Pplant.Iw;  PL.Jr = Pplant.Jr;
PL.d  = Pplant.d;   PL.Jyaw = Pplant.Jyaw;  PL.g = Pplant.g;
PL.Kt = m.Kt;  PL.Ke = m.Ke;  PL.R = m.R;  PL.tauf = m.tau_f;
PL.push_t   = S.push(1);
PL.push_F   = S.push(2);
PL.push_dur = S.push(3);
PL.push_h   = S.push(4);

mc = Pctrl.motor;
CT.Ts = Pctrl.sensor.Ts;
CT.K  = C.K;
CT.FF = C.FF;  CT.tau_ff = C.o.tau_ff;
CT.Kp_psi = C.yaw.Kp;  CT.Kd_psi = C.yaw.Kd;  CT.Ki_psi = C.yaw.Ki;
CT.Vbatt = Pplant.elec.Vbatt;      % olculen batarya gerilimi (PWM = u / Vbatt)
CT.Vdrop = Pplant.elec.Vdrop;
CT.Vdb   = mc.V_deadband;
CT.db_comp = 1;
CT.cpr = mc.cpr;  CT.r = Pctrl.r;  CT.d = Pctrl.d;
CT.sig_th  = Pctrl.sensor.sig_th;
CT.sig_thd = Pctrl.sensor.sig_thd;
CT.sig_gz  = Pctrl.sensor.sig_gz;
CT.imu_bias = deg2rad(S.imu_bias_deg);
CT.gz_bias  = deg2rad(S.gz_bias_dps);
CT.noise = double(S.noise);
CT.kx = C.o.kx;  CT.ky = C.o.ky;  CT.kpsi = C.o.kpsi;
CT.amax = C.o.amax;  CT.vmax = C.o.vmax;  CT.wmax = C.o.wmax;
CT.fall_rad = deg2rad(45);
CT.stop_rad = deg2rad(60);
CT.psi0 = S.REF(1,4);
end
