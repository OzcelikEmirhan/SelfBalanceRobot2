"""Tasarim degerlendirme: her tasarim icin nominal LQR, 8 kosulda 5 senaryo + max aci + itme payi."""
import copy
import numpy as np
from bal import robot, design, stack, ctrl_stack, simulate, PKEYS, push_state, MOTOR_WEAK, flat_matrices, smooth_trap

CONDS = {
    "nominal":          dict(),
    "bos pil 10.0V":    dict(Voc=10.0),
    "dolu pil 12.6V":   dict(Voc=12.6),
    "zayif motor+bos":  dict(Voc=10.0, mot=MOTOR_WEAK),
    "kutu 150 g":       dict(box_g=150.0),
    "kutusuz":          dict(box_g=0.0),
    "Jm x2.5 + 5 ms":   dict(Jm_scale=2.5, _tau=5),
    "IMU sapma 1.5deg": dict(_bias=np.deg2rad(1.5)),
}


def build(designs, conds, tuning):
    """designs: robot() kwargs listesi. Donus: her (tasarim, kosul) icin p, c, tau, bias"""
    rows = []
    for i, dk in enumerate(designs):
        pn = robot(**dk)
        cn = design(pn, **tuning)
        cn["Tz"], cn["tu"] = flat_matrices(pn)
        for cname in conds:
            ck = dict(CONDS[cname])
            tau = ck.pop("_tau", 1); bias = ck.pop("_bias", 0.0)
            pc = robot(**{**dk, **ck})
            rows.append(dict(i=i, cond=cname, p=pc, c=cn, tau=tau, bias=bias))
    return rows


def run_rows(rows, z0, T, noise=True, move=None, turn=None, t_metric=0.0, log_every=1000, Nv=4, **kw):
    B = len(rows)
    P = stack([r["p"] for r in rows], PKEYS)
    C = ctrl_stack([r["c"] for r in rows])
    return simulate(P, C, z0, T, noise=noise, move=move, turn=turn, t_metric=t_metric,
                    tau_sub=[r["tau"] for r in rows], bias=[r["bias"] for r in rows],
                    Nv=np.full(B, Nv), log_every=log_every, **kw)


def full(rows, Nv=4, vmax=0.3, amax=0.4, quick=False, **skw):
    B = len(rows)
    out = {}
    # S1 +10 derece toparlanma
    z0 = np.zeros((6, B)); z0[2] = np.deg2rad(10)
    m, L = run_rows(rows, z0, 6.0, log_every=1, Nv=Nv, **skw)
    th = np.abs(L["th"]); v = np.abs(L["v"])
    bad = (th > np.deg2rad(2.0)) | (v > 0.10)
    last = np.where(bad.any(0), L["t"][::-1][np.argmax(bad[::-1], 0)], 0.0)
    out["rec_t"] = np.where(m["alive"] & ~bad[-1], last, np.inf)
    out["rec_imax"] = m["imax"]; out["rec_tray"] = m["tray"]; out["rec_xexc"] = m["xmax"]
    # S3 statik 20 s
    z0 = np.zeros((6, B))
    m, _ = run_rows(rows, z0, 12.0 if quick else 20.0, t_metric=2.0, Nv=Nv, seed=3, **skw)
    out["st_alive"] = m["alive"]; out["st_thrms"] = np.rad2deg(m["th_rms"]); out["st_du"] = m["du_rms"]
    out["st_xptp"] = m["xmax"] - m["xmin"]; out["st_I"] = m["Iavg"]
    # S4 1 m
    vm, Ta, Tc, Ttot = smooth_trap(np.ones(B), vmax, amax)
    mv = dict(dist=np.ones(B), vm=vm, Ta=Ta, Tc=Tc, t0=np.full(B, 1.0),
              Tz=np.array([r["c"]["Tz"] for r in rows]), tu=np.array([r["c"]["tu"] for r in rows]))
    Tm = 1.0 + Ttot[0] + 4.0
    m, L = run_rows(rows, np.zeros((6, B)), Tm, move=mv, log_every=1, Nv=Nv, seed=5, **skw)
    x = L["x"]; t = L["t"]
    out["mv_alive"] = m["alive"]; out["mv_final"] = x[-1]; out["mv_over"] = x.max(0) - 1.0
    w = t > Tm - 3.0
    out["mv_drift"] = x[w].max(0) - x[w].min(0)
    out["mv_thmax"] = np.rad2deg(m["thmax"]); out["mv_duty"] = m["umax"]; out["mv_imax"] = m["imax"]
    out["mv_tray"] = m["tray"]
    # S5 90 derece
    tn = dict(ang=np.full(B, np.pi / 2), Tt=np.full(B, 1.5), t0=np.full(B, 0.5))
    m, _ = run_rows(rows, np.zeros((6, B)), 4.0, turn=tn, Nv=Nv, seed=7, **skw)
    out["tr_alive"] = m["alive"]; out["tr_err"] = np.rad2deg(np.abs(m["z"][4] - np.pi / 2))
    out["tr_imax"] = m["imax"]
    # S6 maks toparlanabilir aci (gurultusuz)
    lo = np.zeros(B); hi = np.full(B, 70.0)
    for _ in range(7 if quick else 9):
        mid = (lo + hi) / 2
        z0 = np.zeros((6, B)); z0[2] = np.deg2rad(mid)
        m, L = run_rows(rows, z0, 3.0, noise=False, log_every=1000, Nv=Nv, fall_deg=80.0, **skw)
        ok = m["alive"] & (np.abs(m["z"][2]) < np.deg2rad(3))
        lo = np.where(ok, mid, lo); hi = np.where(ok, hi, mid)
    out["maxang"] = lo
    # S7 itme payi (tepsi yuksekliginde yatay impuls, N.s)
    lo = np.zeros(B); hi = np.full(B, 1.5)
    for _ in range(7 if quick else 9):
        mid = (lo + hi) / 2
        z0 = np.zeros((6, B))
        for k, rr in enumerate(rows):
            dq = push_state(rr["p"], mid[k]); z0[1, k] = dq[0]; z0[3, k] = dq[1]
        m, L = run_rows(rows, z0, 3.0, noise=False, log_every=1000, Nv=Nv, fall_deg=80.0, **skw)
        ok = m["alive"] & (np.abs(m["z"][2]) < np.deg2rad(3))
        lo = np.where(ok, mid, lo); hi = np.where(ok, hi, mid)
    out["push"] = lo
    # gecme olcutleri
    out["pass"] = ((out["rec_t"] < 3.0) & out["st_alive"] & (out["st_xptp"] < 0.10) & out["mv_alive"]
                   & (np.abs(out["mv_final"] - 1) < 0.10) & (out["mv_drift"] < 0.03) & out["tr_alive"]
                   & (out["tr_err"] < 5.0))
    return out
