"""Iki tekerlekli denge robotu - JGB37-520 icin vektorlestirilmis (toplu) model ve simulasyon.

Bir 'batch' = B adet bagimsiz robot (tasarim x kosul x senaryo). Tum durumlar (B,) dizileri.
Koordinatlar: x ileri [m], th one egilme + [rad], psi sola donus + [rad].
"""
import numpy as np
from scipy.linalg import solve_discrete_are, expm

g = 9.81

# ------------------------------------------------------------------ motor
MOTOR_NOM = dict(Vn=12.0, rpm_nl=960, I_nl=0.16, T_stall=0.196, I_stall=3.5, N=10.0, Jm=2.0e-6)
MOTOR_WEAK = dict(Vn=12.0, rpm_nl=900, I_nl=0.25, T_stall=0.157, I_stall=2.4, N=10.0, Jm=2.0e-6)


def motor(m):
    R = m["Vn"] / m["I_stall"]
    w = m["rpm_nl"] * 2 * np.pi / 60
    Ke = (m["Vn"] - m["I_nl"] * R) / w          # V/(rad/s) cikis milinde
    Kt = m["T_stall"] / m["I_stall"]            # N.m/A cikis milinde, redukter verimi dahil
    return dict(R=R, Ke=Ke, Kt=Kt, tauf=Kt * m["I_nl"], Jr=m["Jm"] * m["N"] ** 2, cpr=44 * m["N"])


# ------------------------------------------------------------------ yerlesim -> kutle ozellikleri
def layout(D=0.065, H=0.12, batt="low", box_g=35.0, box_h=0.030, track=0.20,
           imu_h=0.030, motor_off=0.007):
    """Govde parcalari: (ad, kutle kg, z [m] aks ustu, dx, dz [m] yunuslama duzlemindeki olculer).
    H: ilac kutusu tepsisinin taban yuksekligi (aks ustu). batt: low | mid | high."""
    z_low = 0.045                       # alt kat (motorlarin hemen ustu)
    z_mid = 0.5 * (z_low + H)
    zb = {"low": z_low + 0.005, "mid": z_mid, "high": H - 0.022}[batt]
    ze = z_mid if batt == "low" else z_low   # surucu/buck/acil stop batarya ile yer degistirir
    hs = H / 0.12
    parts = [
        ("2x JGB37-520 + enkoder", 0.350, motor_off, 0.037, 0.037),
        ("motor yataklari + alt sasi (ABS)", 0.060, 0.000, 0.100, 0.045),
        ("3S 18650 + BMS", 0.155, zb, 0.056, 0.020),
        ("surucu 15 A + buck + sigorta", 0.080, ze, 0.060, 0.025),
        ("acil stop + anahtar", 0.025, ze + 0.01, 0.030, 0.030),
        ("ESP32 + IMU", 0.025, max(imu_h, 0.03), 0.055, 0.015),
        ("alt plaka (ABS)", 0.035, z_low - 0.008, 0.110, 0.004),
        ("orta plaka (ABS)", 0.035, z_mid - 0.015, 0.110, 0.004),
        ("yan duvar / dikmeler (ABS)", 0.045 * hs, 0.5 * H, 0.100, H),
        ("ust tepsi + duvarlar (ABS)", 0.045, H + 0.008, 0.110, 0.020),
        ("kablolar", 0.030, 0.06, 0.08, 0.06),
        ("IR + sarj kontaklari", 0.020, -0.005, 0.03, 0.02),
    ]
    if box_g > 0:
        parts.append(("ilac kutusu", box_g / 1000, H + 0.004 + box_h / 2, 0.06, box_h))
    return parts


def mass_props(parts):
    m = np.array([p[1] for p in parts]); z = np.array([p[2] for p in parts])
    dx = np.array([p[3] for p in parts]); dz = np.array([p[4] for p in parts])
    mb = m.sum(); l = (m * z).sum() / mb
    Ib = (m * (z - l) ** 2).sum() + (m * (dx ** 2 + dz ** 2) / 12).sum()
    return mb, l, Ib


def robot(D=0.065, H=0.12, batt="low", box_g=35.0, track=0.20, imu_h=0.030, mot=MOTOR_NOM,
          Jm_scale=1.0, Voc=11.1, Rint=0.15, motor_off=0.007, mw=None, **kw):
    parts = layout(D=D, H=H, batt=batt, box_g=box_g, track=track, imu_h=imu_h, motor_off=motor_off)
    mb, l, Ib = mass_props(parts)
    mp = motor(mot)
    r = D / 2
    if mw is None:
        mw = 0.030 * (D / 0.065) ** 2 + 0.010          # teker + kaplin
    Iw = 0.6 * mw * r ** 2
    Jr = mp["Jr"] * Jm_scale
    Ipsi = mb * (0.16 ** 2 + 0.10 ** 2) / 12 + 0.350 * 0.045 ** 2
    Jy = Ipsi + 2 * mw * (track / 2) ** 2 + 2 * (Iw + Jr) * (track / (2 * r)) ** 2
    p = dict(mb=mb, l=l, Ib=Ib, mw=mw, r=r, Iw=Iw, Jr=Jr, d=track, Jy=Jy, Voc=Voc, Rint=Rint,
             R=mp["R"], Ke=mp["Ke"], Kt=mp["Kt"], tauf=mp["tauf"], cpr=mp["cpr"],
             imu_h=imu_h, h_tray=H + 0.004, H=H, D=D)
    p.update(kw)
    p["parts"] = parts
    return p


# ------------------------------------------------------------------ dogrusal model + tasarim
def linearize(p):
    r = p["r"]
    M11 = p["mb"] + 2 * p["mw"] + 2 * (p["Iw"] + p["Jr"]) / r ** 2
    M12 = p["mb"] * p["l"] - 2 * p["Jr"] / r
    M22 = p["Ib"] + p["mb"] * p["l"] ** 2 + 2 * p["Jr"]
    Minv = np.linalg.inv(np.array([[M11, M12], [M12, M22]]))
    c = 2 * p["Kt"] / p["R"]; cv = c * p["Ke"]
    Fz = np.array([[0, -cv / r ** 2, 0, cv / r], [0, cv / r, p["mb"] * g * p["l"], -cv]])
    Fu = np.array([[c / r], [-c]])
    acc = Minv @ Fz; accu = Minv @ Fu
    A = np.array([[0, 1, 0, 0], acc[0], [0, 0, 0, 1], acc[1]])
    B = np.array([[0], accu[0], [0], accu[1]])
    return A, B


def c2d(A, B, Ts):
    n = A.shape[0]; M = np.zeros((n + 1, n + 1)); M[:n, :n] = A; M[:n, n:] = B
    E = expm(M * Ts); return E[:n, :n], E[:n, n:]


def design(p, Ts=0.005, xw=0.10, vw=0.25, thw=4.0, wthw=60.0, uw=None, yaw_wn=15.0, yaw_z=1.0):
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, Ts)
    uw = uw or (11.1 - 0.3)
    Q = np.diag([1 / xw ** 2, 1 / vw ** 2, 1 / np.deg2rad(thw) ** 2, 1 / np.deg2rad(wthw) ** 2])
    Rm = np.array([[1 / uw ** 2]])
    P = solve_discrete_are(Ad, Bd, Q, Rm)
    K = np.linalg.solve(Rm + Bd.T @ P @ Bd, Bd.T @ P @ Ad).ravel()
    FF = np.linalg.solve(np.array([[A[1, 2], B[1, 0]], [A[3, 2], B[3, 0]]]),
                         np.array([[-A[1, 1], 1.0], [-A[3, 1], 0.0]]))
    r, d, Jy = p["r"], p["d"], p["Jy"]
    b = (d / (2 * r * Jy)) * 2 * p["Kt"] / p["R"]
    a = (d / (2 * r * Jy)) * (p["Kt"] / p["R"]) * p["Ke"] * d / r
    Kp = yaw_wn ** 2 / b; Kd = max((2 * yaw_z * yaw_wn - a) / b, 0.0)
    cl = np.linalg.eigvals(Ad - Bd @ K[None, :])
    return dict(K=K, FFth=FF[0, 1], FFuv=FF[1, 0], FFua=FF[1, 1], yKp=Kp, yKd=Kd, yKi=2 * Kp,
                Vdb=p["tauf"] * p["R"] / p["Kt"], A=A, B=B,
                ol=np.linalg.eigvals(A), cl=np.log(cl.astype(complex)) / Ts)


# ------------------------------------------------------------------ toplu simulasyon
PKEYS = ["mb", "l", "Ib", "mw", "r", "Iw", "Jr", "d", "Jy", "Voc", "Rint", "R", "Ke", "Kt", "tauf",
         "cpr", "imu_h", "h_tray"]


def stack(plist, keys):
    return {k: np.array([p[k] for p in plist], float) for k in keys}


def trap(t, dist, vmax, amax, t0):
    """trapez hiz profili, vektorel. dondurur x, v, a"""
    sg = np.sign(dist); Dd = np.abs(dist)
    ta = vmax / amax
    short = Dd < vmax * ta
    ta = np.where(short, np.sqrt(Dd / amax), ta)
    vm = np.where(short, amax * ta, vmax)
    tc = np.where(vm > 0, (Dd - vm * ta) / np.maximum(vm, 1e-12), 0.0)
    s = t - t0
    q = s - ta - tc
    x = np.select([s <= 0, s < ta, s < ta + tc, s < 2 * ta + tc],
                  [0 * s, 0.5 * amax * s ** 2, 0.5 * amax * ta ** 2 + vm * (s - ta),
                   0.5 * amax * ta ** 2 + vm * tc + vm * q - 0.5 * amax * q ** 2], Dd)
    v = np.select([s <= 0, s < ta, s < ta + tc, s < 2 * ta + tc],
                  [0 * s, amax * s, vm + 0 * s, vm - amax * q], 0 * s)
    a = np.select([s <= 0, s < ta, s < ta + tc, s < 2 * ta + tc],
                  [0 * s, amax + 0 * s, 0 * s, -amax + 0 * s], 0 * s)
    return sg * x, sg * v, sg * a


def cubic_turn(t, ang, Tt, t0):
    s = np.clip((t - t0) / Tt, 0, 1)
    inside = (s > 0) & (s < 1)
    return ang * (3 * s ** 2 - 2 * s ** 3), np.where(inside, ang * (6 * s - 6 * s ** 2) / Tt, 0.0)


def simulate(P, C, z0, T, Ts=0.005, sub=5, noise=True, seed=0, tau_sub=None, bias=None, Nv=None,
             move=None, turn=None, t_metric=0.0, log_every=1, cf_alpha=0.99, dlpf=True,
             vel_lpf=None, fall_deg=45.0, acc_comp=0.0):
    """P: parametre dizileri (B,), C: denetleyici dizileri, z0: (6,B).
    move: dict(dist, vmax, amax, t0) dizileri; turn: dict(ang, Tt, t0)."""
    B = len(P["mb"])
    rng = np.random.default_rng(seed)
    dt = Ts / sub
    nctrl = int(round(T / Ts))
    z = np.array(z0, float).copy()
    # tau_sub: olcumden PWM'e gecikme, alt adim (dt = Ts/sub) cinsinden
    tau_sub = np.full(B, 1, int) if tau_sub is None else np.asarray(tau_sub, int)
    bias = np.zeros(B) if bias is None else np.asarray(bias, float)
    Nv = np.full(B, 4, int) if Nv is None else np.asarray(Nv, int)
    maxd = int(np.ceil(tau_sub.max() / sub)) + 1; maxN = int(Nv.max())
    ar = np.arange(B)
    r, d = P["r"], P["d"]
    M11 = P["mb"] + 2 * P["mw"] + 2 * (P["Iw"] + P["Jr"]) / r ** 2
    mbl = P["mb"] * P["l"]; c12 = 2 * P["Jr"] / r
    M22 = P["Ib"] + P["mb"] * P["l"] ** 2 + 2 * P["Jr"]
    q = 2 * np.pi / P["cpr"]

    def dyn(z, vL, vR):
        x, v, th, thd, psi, psid = z
        aL = (v - psid * d / 2) / r - thd
        aR = (v + psid * d / 2) / r - thd
        iL = (vL - P["Ke"] * aL) / P["R"]; iR = (vR - P["Ke"] * aR) / P["R"]
        tL = P["Kt"] * iL - P["tauf"] * np.tanh(aL / 0.05)
        tR = P["Kt"] * iR - P["tauf"] * np.tanh(aR / 0.05)
        tau = tL + tR
        c = np.cos(th); s = np.sin(th)
        M12 = mbl * c - c12
        r1 = tau / r + mbl * s * thd ** 2
        r2 = -tau + mbl * g * s
        det = M11 * M22 - M12 ** 2
        xdd = (M22 * r1 - M12 * r2) / det
        thdd = (M11 * r2 - M12 * r1) / det
        psidd = d / (2 * r) * (tR - tL) / P["Jy"]
        return np.array([v, xdd, thd, thdd, psid, psidd]), iL, iR

    # denetleyici durumlari
    th_hat = z[2] + bias
    gy_f = z[3].copy(); fx_f = -g * np.sin(z[2]); fz_f = g * np.cos(z[2])
    xh_hist = np.zeros((maxN + 1, B)); xh0 = None
    psi_hat = z[4].copy(); yI = np.zeros(B); af = np.zeros(B)
    duty_buf = np.zeros((maxd + 1, B))
    Vmeas = P["Voc"].copy(); iL = np.zeros(B); iR = np.zeros(B)
    xdd = np.zeros(B); thdd = np.zeros(B)
    alive = np.ones(B, bool); t_fall = np.full(B, np.inf)
    a_dl = 1 - np.exp(-2 * np.pi * 44 * Ts) if dlpf else 1.0
    m = dict(imax=np.zeros(B), umax=np.zeros(B), tray=np.zeros(B), thmax=np.zeros(B),
             th_sq=np.zeros(B), u_sq=np.zeros(B), du_sq=np.zeros(B), n=0,
             xmin=np.full(B, np.inf), xmax=np.full(B, -np.inf), Iabs=np.zeros(B))
    nlog = nctrl // log_every + 1
    L = {k: np.zeros((nlog, B), np.float32) for k in ["x", "v", "th", "psi", "u", "iL", "iR", "xr", "thh", "vh"]}
    L["t"] = np.zeros(nlog)
    li = 0; u_prev = np.zeros(B)
    if vel_lpf:
        vh_f = np.zeros(B)
    for k in range(nctrl):
        t = k * Ts
        # -------- olcum
        x, v, th, thd, psi, psid = z
        hI = P["imu_h"]
        ax_w = xdd + hI * (thdd * np.cos(th) - thd ** 2 * np.sin(th))
        az_w = hI * (-thdd * np.sin(th) - thd ** 2 * np.cos(th)) + g
        fbx = ax_w * np.cos(th) - az_w * np.sin(th)
        fbz = ax_w * np.sin(th) + az_w * np.cos(th)
        gy = thd + (rng.normal(0, np.deg2rad(0.1), B) if noise else 0)
        gz = psid + (rng.normal(0, np.deg2rad(0.1), B) if noise else 0)
        if noise:
            fbx = fbx + rng.normal(0, 0.04, B); fbz = fbz + rng.normal(0, 0.04, B)
        if k == 0:
            a_ref_prev = np.zeros(B)
        fbx = fbx - acc_comp * a_ref_prev       # referans ivmesiyle ivmeolcer duzeltmesi
        gy_f += a_dl * (gy - gy_f); fx_f += a_dl * (fbx - fx_f); fz_f += a_dl * (fbz - fz_f)
        th_acc = np.arctan2(-fx_f, fz_f) + bias
        th_hat = cf_alpha * (th_hat + gy_f * Ts) + (1 - cf_alpha) * th_acc
        phL = (x - psi * d / 2) / r; phR = (x + psi * d / 2) / r
        cL = np.floor((phL - th) / q); cR = np.floor((phR - th) / q)
        al = 0.5 * (cL + cR) * q
        xh = r * (al + th_hat)
        if xh0 is None:
            xh0 = xh.copy(); xh_hist[:] = xh
        xh_hist = np.roll(xh_hist, 1, axis=0); xh_hist[0] = xh
        vh = (xh - xh_hist[Nv, ar]) / (Nv * Ts)
        if vel_lpf:
            vh_f += (1 - np.exp(-Ts / vel_lpf)) * (vh - vh_f); vh = vh_f
        psi_enc = r * (cR - cL) * q / d
        psi_hat = 0.98 * (psi_hat + gz * Ts) + 0.02 * psi_enc
        # tray icin kayma orani (tepsi yuksekliginde ozgul kuvvet)
        hT = P["h_tray"]
        ax_t = xdd + hT * (thdd * np.cos(th) - thd ** 2 * np.sin(th))
        az_t = hT * (-thdd * np.sin(th) - thd ** 2 * np.cos(th)) + g
        ftx = ax_t * np.cos(th) - az_t * np.sin(th); ftz = ax_t * np.sin(th) + az_t * np.cos(th)
        # -------- referans
        zr = None
        if move is not None and "Tz" in move:
            Y = smooth_trap_Y(t, move["dist"], move["vm"], move["Ta"], move["Tc"], move["t0"])
            zr = np.einsum("bij,jb->ib", move["Tz"], Y[:4])
            ur = np.einsum("bj,jb->b", move["tu"], Y)
            xr, vr, arf = zr[0], zr[1], np.zeros(B)
            a_ref_prev = Y[2]
        elif move is not None:
            xr, vr, arf = trap(t, move["dist"], move["vmax"], move["amax"], move["t0"])
        else:
            xr = vr = arf = np.zeros(B)
        if turn is not None:
            pr, wr = cubic_turn(t, turn["ang"], turn["Tt"], turn["t0"])
        else:
            pr = wr = np.zeros(B)
        af += (1 - np.exp(-Ts / 0.15)) * (arf - af)
        # -------- kontrol
        if zr is not None:
            e0 = xh - xh0 - zr[0]; e1 = vh - zr[1]; e2 = th_hat - zr[2]; e3 = gy_f - zr[3]
            uff = ur
        else:
            e0 = xh - xh0 - xr; e1 = vh - vr; e2 = th_hat - C["FFth"] * af; e3 = gy_f
            uff = C["FFuv"] * vr + C["FFua"] * af
        u0 = -(C["K"][:, 0] * e0 + C["K"][:, 1] * e1 + C["K"][:, 2] * e2 + C["K"][:, 3] * e3) + uff
        if "Ku" in C:
            if k == 0:
                uh = np.zeros((C["Ku"].shape[1], B))
            u0 = u0 - (C["Ku"].T * uh).sum(0)
            u0 = np.clip(u0, -0.98 * Vmeas, 0.98 * Vmeas)
            uh = np.roll(uh, 1, axis=0); uh[0] = u0 - uff
        ey = pr - psi_hat
        yI = np.clip(yI + ey * Ts, -0.2, 0.2)
        dl = C["yKp"] * np.clip(ey, -0.5, 0.5) + C["yKd"] * (wr - gz) + C["yKi"] * yI
        Vlim = 0.98 * Vmeas
        uL = np.clip(u0 - dl, -Vlim, Vlim); uR = np.clip(u0 + dl, -Vlim, Vlim)
        db = C["Vdb"]
        uL = uL + db * np.clip(uL / 0.1, -1, 1); uR = uR + db * np.clip(uR / 0.1, -1, 1)
        dL = np.clip(uL / Vmeas, -0.98, 0.98); dR = np.clip(uR / Vmeas, -0.98, 0.98)
        dL[~alive] = 0; dR[~alive] = 0
        # tampon[0] = bu ornekte hesaplanan; gecikme=1 -> bir onceki ornegin komutu uygulanir
        if k == 0:
            dutyR_buf = np.zeros_like(duty_buf)
        duty_buf = np.roll(duty_buf, 1, axis=0); duty_buf[0] = dL
        dutyR_buf = np.roll(dutyR_buf, 1, axis=0); dutyR_buf[0] = dR
        # -------- metrikler
        if t >= t_metric:
            act = alive
            m["imax"] = np.maximum(m["imax"], np.where(act, np.maximum(np.abs(iL), np.abs(iR)), 0))
            m["umax"] = np.maximum(m["umax"], np.where(act, np.maximum(np.abs(dL), np.abs(dR)), 0))
            m["tray"] = np.maximum(m["tray"], np.where(act, np.abs(ftx / ftz), 0))
            m["thmax"] = np.maximum(m["thmax"], np.abs(th))
            m["th_sq"] += th ** 2; m["u_sq"] += u0 ** 2; m["du_sq"] += (u0 - u_prev) ** 2; m["n"] += 1
            m["xmin"] = np.minimum(m["xmin"], x); m["xmax"] = np.maximum(m["xmax"], x)
            m["Iabs"] += (np.abs(iL) + np.abs(iR)) * Ts
        u_prev = u0
        if k % log_every == 0:
            for kk, vv in [("x", x), ("v", v), ("th", th), ("psi", psi), ("u", u0), ("iL", iL),
                           ("iR", iR), ("xr", xr), ("thh", th_hat), ("vh", vh)]:
                L[kk][li] = vv
            L["t"][li] = t; li += 1
        # -------- tesis (RK4)
        for j in range(sub):
            lag = np.clip(np.ceil((tau_sub - j) / sub), 0, maxd).astype(int)
            aL_d = duty_buf[lag, ar]; aR_d = dutyR_buf[lag, ar]
            Vbus = P["Voc"] - P["Rint"] * (np.abs(iL) + np.abs(iR) + 0.15)
            vL = aL_d * Vbus; vR = aR_d * Vbus
            k1, iL, iR = dyn(z, vL, vR)
            k2, _, _ = dyn(z + dt / 2 * k1, vL, vR)
            k3, _, _ = dyn(z + dt / 2 * k2, vL, vR)
            k4, _, _ = dyn(z + dt * k3, vL, vR)
            zn = z + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            z = np.where(alive, zn, z)
            xdd = np.where(alive, k1[1], 0); thdd = np.where(alive, k1[3], 0)
        Vmeas += (1 - np.exp(-Ts / 0.05)) * (Vbus - Vmeas)
        fell = alive & (np.abs(z[2]) > np.deg2rad(fall_deg))
        t_fall[fell] = t; alive &= ~fell
    for kk in L:
        L[kk] = L[kk][:li]
    m["z"] = z; m["alive"] = alive; m["t_fall"] = t_fall
    n = max(m["n"], 1)
    m["th_rms"] = np.sqrt(m["th_sq"] / n); m["u_rms"] = np.sqrt(m["u_sq"] / n); m["du_rms"] = np.sqrt(m["du_sq"] / n)
    m["Iavg"] = m["Iabs"] / max(T - t_metric, Ts)
    return m, L


# ------------------------------------------------------------------ duz cikis (flatness) referansi
S9 = np.array([0, 0, 0, 0, 0, 126, -420, 540, -315, 70], float)   # 9. derece smoothstep katsayilari


def s9(tau, k):
    """smoothstep9'un k. turevi (tau'ya gore), tau [0,1] disinda sabit"""
    c = S9.copy()
    for _ in range(k):
        c = np.array([c[i] * i for i in range(1, len(c))])
    tau = np.clip(tau, 0, 1)
    return sum(ci * tau ** i for i, ci in enumerate(c))


_tt = np.linspace(0, 1, 2001)
S9_VMAX = s9(_tt, 1).max(); S9_AMAX = np.abs(s9(_tt, 2)).max(); S9_JMAX = np.abs(s9(_tt, 3)).max()


def s9_int(tau):
    """integral_0^tau s9; tau>1 icin dogrusal devam"""
    c = np.array([S9[i] / (i + 1) for i in range(len(S9))])
    tc = np.clip(tau, 0, 1)
    I = sum(ci * tc ** (i + 1) for i, ci in enumerate(c))
    return I + np.maximum(tau - 1, 0)


def smooth_trap(dist, vmax=0.3, amax=0.4):
    """hiz rampalari smoothstep9 olan yamuk profil -> (vm, Ta, Tc, toplam sure)"""
    dist = np.abs(np.asarray(dist, float))
    vm = np.minimum(vmax, np.sqrt(dist * amax / S9_VMAX))
    Ta = np.where(vm > 0, S9_VMAX * vm / amax, 0.0)
    Tc = np.where(vm > 0, dist / np.maximum(vm, 1e-12) - Ta, 0.0)
    return vm, Ta, Tc, 2 * Ta + Tc


def smooth_trap_Y(t, dist, vm, Ta, Tc, t0):
    """duz cikis turevleri [y, y1..y4] (5,B)"""
    sg = np.sign(dist); Ta_ = np.maximum(Ta, 1e-9)
    t1 = (t - t0) / Ta_; t2 = (t - t0 - Ta - Tc) / Ta_
    Y = [sg * vm * Ta * (s9_int(t1) - s9_int(t2))]
    for k in range(4):
        Y.append(sg * vm / Ta_ ** k * (s9(t1, k) - s9(t2, k)) * ((t1 > 0) if k == 0 else 1))
    Y[1] = sg * vm * (s9(t1, 0) * (t1 > 0) - s9(t2, 0) * (t2 > 0))
    return np.array(Y)


def flat_matrices(p):
    """z = Tz @ [y, y1, y2, y3],  u = tu @ [y, y1, y2, y3, y4]; y: duz cikis (durgunken y = x)"""
    A, B = linearize(p)
    Cc = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(4)])
    gam = np.linalg.inv(Cc)[-1]
    O0 = np.vstack([gam @ np.linalg.matrix_power(A, k) for k in range(4)])
    gam = gam * np.linalg.inv(O0)[0, 0]
    O = np.vstack([gam @ np.linalg.matrix_power(A, k) for k in range(4)])
    Tz = np.linalg.inv(O)
    g3b = (gam @ np.linalg.matrix_power(A, 3) @ B).item()
    tu = np.zeros(5)
    tu[:4] = -(gam @ np.linalg.matrix_power(A, 4) @ Tz) / g3b
    tu[4] = 1.0 / g3b
    return Tz, tu


def ctrl_stack(clist):
    out = dict(K=np.array([c["K"] for c in clist]), **{k: np.array([c[k] for c in clist])
               for k in ["FFth", "FFuv", "FFua", "yKp", "yKd", "yKi", "Vdb"]})
    if "Ku" in clist[0]:
        out["Ku"] = np.array([c["Ku"] for c in clist])
    return out


def push_state(p, J):
    """tepsi yuksekliginde yatay itme impulsu J [N.s] -> baslangic hizlari"""
    r = p["r"]
    M11 = p["mb"] + 2 * p["mw"] + 2 * (p["Iw"] + p["Jr"]) / r ** 2
    M12 = p["mb"] * p["l"] - 2 * p["Jr"] / r
    M22 = p["Ib"] + p["mb"] * p["l"] ** 2 + 2 * p["Jr"]
    dq = np.linalg.solve(np.array([[M11, M12], [M12, M22]]), np.array([J, J * p["h_tray"]]))
    return dq
