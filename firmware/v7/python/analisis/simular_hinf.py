"""
Simulador del controlador H-inf del firmware v6 (comando C1 / C2) frente al PID.

Lee los coeficientes de mainSystem/hinfCoeffs.h (los mismos que se flashean) y replica
plantController.cpp::HinfController:
    e   = ref_filtrada - theta
    uK  = D*e + cS*xs + CF.xf
    tau = mgl*sin(theta) + k0*e + uK          (saturado en TORQUE_SAT)
    xs <- aS*xs + bS*e   (no avanza si satura en la direccion del error; limitado)
    xf <- AF*xf + BF*e
La planta es la de simular_pid.py: friccion viscosa y de Coulomb, retardo de 1er orden del
motor, error de mgl y empuje en reversa configurables.

Uso:
    python simular_hinf.py                              -> H-inf (todos los juegos) vs PID 27/27/7.5
    python simular_hinf.py --juego retardo --w 0        -> un juego, sin prefiltro
    python simular_hinf.py --pasos 40:50 50:80 --lag 0.1 --graficar
"""
import argparse
import os
import re

import numpy as np
import matplotlib.pyplot as plt

import simular_pid as sp

RUTA_COEFS = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                                           "mainSystem", "hinfCoeffs.h"))


def leer_coeficientes(ruta=RUTA_COEFS):
    """Parsea HINF_JUEGOS[] de hinfCoeffs.h -> lista de dicts."""
    texto = open(ruta).read()
    cuerpo = texto[texto.index("HINF_JUEGOS[] = {"):]
    juegos = []
    for bloque in re.findall(r'\{\s*//[^\n]*\n(.*?)\n    \}', cuerpo, re.S):
        nombre = re.search(r'"([^"]+)"', bloque).group(1)
        sin_coment = re.sub(r"//[^\n]*", "", bloque.split('"', 2)[2])
        nums = [float(x) for x in re.findall(r"[-+]?\d+\.?\d*(?:[eE][-+]?\d+)?", sin_coment)]
        ts, k0, D, aS, bS, cS, nF = nums[:7]
        nF = int(nF)
        n_max = int(round((-2 + np.sqrt(4 + 4 * (len(nums) - 8))) / 2))   # n^2 + 2n = len - 8
        AF = np.array(nums[7:7 + n_max * n_max]).reshape(n_max, n_max)[:nF, :nF]
        BF = np.array(nums[7 + n_max * n_max:7 + n_max * n_max + n_max])[:nF]
        CF = np.array(nums[7 + n_max * n_max + n_max:7 + n_max * n_max + 2 * n_max])[:nF]
        juegos.append(dict(nombre=nombre, ts=ts, k0=k0, D=D, aS=aS, bS=bS, cS=cS, nF=nF,
                           AF=AF, BF=BF, CF=CF, tau_pref=nums[-1]))
    return juegos


def simular(c, th0, ref, tau_w=-1.0, T=10.0, lag=0.05, fric=3e-4, pwm_max=100.0,
            mgl_real=sp.MGL, reversa=1.0):
    """Devuelve t, theta[°], referencia filtrada[°], torque pedido[N m]. tau_w < 0 -> auto del juego."""
    if abs(c["ts"] - sp.TS) > 1e-9:
        raise SystemExit(f"Juego '{c['nombre']}' discretizado con Ts={c['ts']}, simulador con {sp.TS}")
    if tau_w < 0:
        tau_w = c["tau_pref"]
    tau_max = sp.K_TORQUE * (pwm_max / 100 * sp.V_ALIM - sp.V_DZ)
    lim_xs = 2.5 * tau_max / abs(c["cS"])
    signo_modo = 1.0 if c["cS"] >= 0 else -1.0

    th, w, tau_m = np.radians(th0), 0.0, 0.0
    xs, xf = 0.0, np.zeros(c["nF"])
    rf, r = th0, ref
    n = int(T / sp.TS)
    t_out, th_out, rf_out, tau_out = (np.zeros(n) for _ in range(4))
    for i in range(n):
        rf = rf + (r - rf) * (sp.TS / (tau_w + sp.TS)) if tau_w > 0 else r
        e = np.radians(rf) - th
        uK = c["D"] * e + c["cS"] * xs + c["CF"] @ xf
        tau = c["k0"] * e + uK + sp.MGL * np.sin(th)
        sat = 1 if tau > tau_max else (-1 if tau < -tau_max else 0)
        if sat * e * signo_modo <= 0:
            xs = c["aS"] * xs + c["bS"] * e
        xs = np.clip(xs, -lim_xs, lim_xs)
        xf = c["AF"] @ xf + c["BF"] * e
        tau_cmd = tau
        tau = np.clip(tau, -tau_max, tau_max)
        for _ in range(8):                       # planta con subpasos (igual que simular_pid.py)
            dt = sp.TS / 8
            tau_m += (tau - tau_m) * (dt / lag) if lag > 0 else (tau - tau_m)
            tau_ef = tau_m if tau_m >= 0 else reversa * tau_m
            acc = (tau_ef - mgl_real * np.sin(th) - sp.B * w) / sp.J
            if fric > 0:
                if abs(w) < 1e-3 and abs(acc * sp.J) < fric:
                    w, acc = 0.0, 0.0
                else:
                    acc -= fric * np.sign(w if abs(w) > 1e-3 else acc) / sp.J
            w += acc * dt
            th += w * dt
        t_out[i], th_out[i], rf_out[i], tau_out[i] = i * sp.TS, np.degrees(th), rf, tau_cmd
    return t_out, th_out, rf_out, tau_out


def main():
    ap = argparse.ArgumentParser(description="Simulador del H-inf del firmware v6 vs PID")
    ap.add_argument("--juego", action="append", help="nombre del juego H-inf (se puede repetir); por defecto todos")
    ap.add_argument("--w", type=float, default=-1.0, help="tau del prefiltro [s]; -1 = auto, 0 = sin")
    ap.add_argument("--pid", nargs=3, type=float, default=[27, 27, 7.5], metavar=("KP", "KI", "KD"))
    ap.add_argument("--sin-pid", action="store_true", help="no comparar con el PID")
    ap.add_argument("--pasos", nargs="+", default=["0:10", "20:40", "50:80", "120:130", "90:180"])
    ap.add_argument("--lag", type=float, default=0.05, help="retardo del motor [s]")
    ap.add_argument("--fric", type=float, default=3e-4, help="friccion de Coulomb [N m]")
    ap.add_argument("--mgl-real", type=float, default=sp.MGL, help="mgl de la planta (error de modelo)")
    ap.add_argument("--reversa", type=float, default=1.0, help="empuje en reversa / empuje directo")
    ap.add_argument("--graficar", action="store_true")
    args = ap.parse_args()

    juegos = leer_coeficientes()
    if args.juego:
        juegos = [j for j in juegos if j["nombre"] in args.juego]
        if not juegos:
            raise SystemExit("Juego no encontrado en hinfCoeffs.h")
    pasos = [tuple(float(x) for x in p.split(":")) for p in args.pasos]
    kw = dict(lag=args.lag, fric=args.fric, mgl_real=args.mgl_real, reversa=args.reversa)

    casos = [(f"H-inf '{j['nombre']}'", lambda a, r, j=j: simular(j, a, r, tau_w=args.w, **kw)) for j in juegos]
    if not args.sin_pid:
        Kp, Ki, Kd = args.pid
        casos.append((f"PID {Kp:g}/{Ki:g}/{Kd:g}",
                      lambda a, r: sp.simular(Kp, Ki, Kd, a, r, tau_w=args.w, **kw)))

    if args.graficar:
        fig, axs = plt.subplots(len(pasos), 1, figsize=(10, 2.6 * len(pasos)), squeeze=False)
    colores = ["#257de0", "#f47230", "#00b894", "#6a4ce2"]

    print(f"lag={args.lag*1e3:.0f} ms  fric={args.fric:g}  mgl_real={args.mgl_real:g}  reversa={args.reversa:g}  prefiltro={'auto' if args.w < 0 else args.w}")
    for k, (nombre, fn) in enumerate(casos):
        print(f"\n{nombre}")
        for i, (a, r) in enumerate(pasos):
            res = fn(a, r)
            t, th, rf = res[0], res[1], res[2]
            os_, tr, ts = sp.metricas(t, th, a, r)
            print(f"  {a:g}->{r:g}: sobrepico {os_:5.1f} %   t90 {tr:4.2f} s   asent.2% {ts:5.2f} s   error final {th[-1]-r:+.2f}°")
            if args.graficar:
                ax = axs[i, 0]
                ax.plot(t, th, color=colores[k % 4], lw=1.6, label=nombre)
                ax.plot(t, rf, "--", color=colores[k % 4], lw=1, alpha=0.6)
                ax.axhline(r, color="#8a8a8a", lw=0.8, ls=":")
                ax.set_ylabel(f"{a:g}→{r:g} [°]")
                ax.grid(True, color="#dddddd", lw=0.6)
                ax.spines[["top", "right"]].set_visible(False)

    if args.graficar:
        axs[0, 0].legend(frameon=False, fontsize=8)
        axs[-1, 0].set_xlabel("Tiempo [s]   (discontinua: referencia tras el prefiltro)")
        fig.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()
