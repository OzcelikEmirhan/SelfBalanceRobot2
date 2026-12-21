"""Gecikme, IMU DLPF, tamamlayici filtre ve enkoder hiz penceresi dahil dogrusal kapali cevrim analizi
ve gecikmeye duyarli LQR tasarimi."""
import numpy as np
from scipy.linalg import expm, solve_discrete_are
from bal import linearize, c2d


def gammas(A, B, Ts, tau):
    """giris tau [s] gecikmeli (tau = d*Ts + f*Ts). z+ = Ad z + G0 u_{k-d} + G1 u_{k-d-1}"""
    d = int(np.floor(tau / Ts + 1e-9)); f = tau / Ts - d
    n = A.shape[0]

    def intg(T):
        M = np.zeros((n + 1, n + 1)); M[:n, :n] = A; M[:n, n:] = B
        E = expm(M * T); return E[:n, :n], E[:n, n:]
    Ad, _ = intg(Ts)
    E1, G0 = intg((1 - f) * Ts)
    _, Gf = intg(f * Ts)
    G1 = E1 @ Gf
    return Ad, G0, G1, d


def design_delay_lqr(p, Ts=0.005, tau=0.005, xw=0.10, vw=0.25, thw=4.0, wthw=60.0, uw=10.8, m=None):
    """[z; u_{k-1} .. u_{k-m}] uzerinde LQR. Donus: Kz (4), Ku (m)"""
    A, B = linearize(p)
    Ad, G0, G1, d = gammas(A, B, Ts, tau)
    m = m or (d + 1)
    n = 4 + m
    F = np.zeros((n, n)); H = np.zeros((n, 1))
    F[:4, :4] = Ad
    # u_k -> z_{k+1} katkisi: d==0 ise G0 dogrudan, aksi halde gecmisten
    if d == 0:
        H[:4, 0] = G0[:, 0]
        F[:4, 4] = G1[:, 0]                 # u_{k-1}
    else:
        F[:4, 4 + d - 1] += G0[:, 0]        # u_{k-d}
        F[:4, 4 + d] += G1[:, 0]            # u_{k-d-1}
    H[4, 0] = 1.0
    for j in range(1, m):
        F[4 + j, 4 + j - 1] = 1.0
    Q = np.zeros((n, n))
    Q[:4, :4] = np.diag([1 / xw ** 2, 1 / vw ** 2, 1 / np.deg2rad(thw) ** 2, 1 / np.deg2rad(wthw) ** 2])
    R = np.array([[1 / uw ** 2]])
    P = solve_discrete_are(F, H, Q, R)
    K = np.linalg.solve(R + H.T @ P @ H, H.T @ P @ F).ravel()
    return K[:4], K[4:]


def closed_loop(p, Kz, Ku=(), Ts=0.005, tau=0.001, dlpf_hz=44.0, Nv=4, cf=0.99, imu_h=0.0, kscale=1.0):
    """Tam ayrik kapali cevrim matrisi. Kz: [x, v, th, thd] kazanclari (u = -K e), Ku: gecmis girisler."""
    A, B = linearize(p)
    Ad, G0, G1, d = gammas(A, B, Ts, tau)
    Ku = np.atleast_1d(np.asarray(Ku, float))
    m = max(d + 2, len(Ku), 1)
    r = p["r"]
    # s = [z(4), gf, thh, xh_{k-1..k-N} (N), u_{k-1..k-m} (m)]
    N = Nv
    n = 4 + 2 + N + m
    iz = slice(0, 4); igf = 4; ith = 5; ixh = 6; iu = 6 + N
    a = 1 - np.exp(-2 * np.pi * dlpf_hz * Ts) if dlpf_hz else 1.0
    E = np.eye(n)
    # olcum guncellemesi (satir vektorleri)
    gf = (1 - a) * E[igf] + a * E[3]
    thh = cf * (E[ith] + Ts * gf) + (1 - cf) * E[2]
    xh = E[0] - r * E[2] + r * thh
    vh = (xh - E[ixh + N - 1]) / (N * Ts)
    u = -kscale * (Kz[0] * xh + Kz[1] * vh + Kz[2] * thh + Kz[3] * gf)
    for j, kj in enumerate(Ku):
        u = u - kscale * kj * E[iu + j]
    M = np.zeros((n, n))
    # tesis
    M[0:4] = Ad @ E[0:4]
    uk = [u] + [E[iu + j] for j in range(m)]       # uk[j] = u_{k-j}
    M[0:4] += np.outer(G0[:, 0], uk[d]) + np.outer(G1[:, 0], uk[d + 1])
    M[igf] = gf; M[ith] = thh
    M[ixh] = xh
    for j in range(1, N):
        M[ixh + j] = E[ixh + j - 1]
    M[iu] = u
    for j in range(1, m):
        M[iu + j] = E[iu + j - 1]
    return M


def rho(*args, **kw):
    return np.abs(np.linalg.eigvals(closed_loop(*args, **kw))).max()


def margins(p, Kz, Ku=(), Ts=0.005, tau=0.001, **kw):
    """kazanc payi (alt/ust) ve gecikme payi [ms]"""
    def stable(**kk):
        return rho(p, Kz, Ku, Ts=Ts, **{**dict(tau=tau), **kw, **kk}) < 1.0
    if not stable():
        return dict(stable=False, gm_lo=np.nan, gm_hi=np.nan, dm=0.0)
    lo, hi = 0.05, 1.0
    for _ in range(25):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if stable(kscale=mid) else (mid, hi)
    gm_lo = hi
    lo, hi = 1.0, 20.0
    if stable(kscale=hi):
        gm_hi = np.inf
    else:
        for _ in range(25):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if stable(kscale=mid) else (lo, mid)
        gm_hi = lo
    lo, hi = tau, tau + 0.05
    for _ in range(20):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if stable(tau=mid) else (lo, mid)
    return dict(stable=True, gm_lo=gm_lo, gm_hi=gm_hi, dm=(lo - tau) * 1e3)
