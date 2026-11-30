"""
Simulador del lazo de control (PID) del firmware v6 para probar ganancias antes de flashear.
El H-inf (comando C) se simula con simular_hinf.py, que reutiliza esta planta.

Replica plantController.cpp: Ts = 4 ms, PID en torque con derivada sobre el gyro filtrado,
compensacion de gravedad, prefiltro de referencia (tau = Kp/Ki por defecto), anti-windup
condicional + limite, modelo del motor con saturacion en TORQUE_SAT.
La planta incluye friccion viscosa b, friccion de Coulomb y un retardo de 1er orden del motor
(no modelados en el firmware) para comprobar robustez.

Uso:
    python simular_pid.py                         -> compara ganancias actuales vs. anteriores
    python simular_pid.py --k 27 27 7.5           -> unas ganancias concretas
    python simular_pid.py --k 27 27 7.5 --w 0     -> sin prefiltro
    python simular_pid.py --pasos 0:10 20:40 40:80 --graficar
    python simular_pid.py --pasos 130:180 --mgl-real 0.0118 --reversa 0.6   -> robustez cerca de 180°
"""
import argparse

import numpy as np
import matplotlib.pyplot as plt

# Parametros (iguales al firmware)
J = 4.4823e-4
MGL = 0.0107
B = 0.000675
TS = 0.004
K_TORQUE = 0.00375
V_DZ = 0.699
V_ALIM = 5.3
TAU_SAT = K_TORQUE * (V_ALIM - V_DZ)
TAU_GYRO = 1.35e-3
AW = 2.5


def simular(Kp, Ki, Kd, th0, ref, tau_w=-1.0, T=10.0, lag=0.05, fric=3e-4, pwm_max=100.0,
            mgl_real=MGL, reversa=1.0):
    """Devuelve t, theta[°], referencia filtrada[°], torque pedido[N m]. tau_w < 0 -> Kp/Ki.
    mgl_real: mgl de la planta (el controlador compensa con MGL). reversa: fraccion del empuje
    que da la helice girando al reves (1 = simetrica)."""
    if tau_w < 0:
        tau_w = Kp / Ki if Ki > 0 else 0.0
    alpha = TS / (TAU_GYRO + TS)
    tau_max = K_TORQUE * (pwm_max / 100 * V_ALIM - V_DZ)
    max_int = tau_max * AW / (J * Ki) if Ki > 0 else 0.0

    th, w, integ, gz, tau_m = np.radians(th0), 0.0, 0.0, 0.0, 0.0
    rf, r = th0, ref
    sat = 0
    n = int(T / TS)
    t_out, th_out, rf_out, tau_out = (np.zeros(n) for _ in range(4))
    for i in range(n):
        rf = rf + (r - rf) * (TS / (tau_w + TS)) if tau_w > 0 else r
        e = np.radians(rf) - th
        gz = alpha * w + (1 - alpha) * gz
        if Ki > 0:
            if sat * e <= 0:
                integ += e * TS
            integ = np.clip(integ, -max_int, max_int)
        tau = J * (Kp * e + Ki * integ - Kd * gz) + MGL * np.sin(th)
        sat = 1 if tau > tau_max else (-1 if tau < -tau_max else 0)
        tau = np.clip(tau, -tau_max, tau_max)
        for _ in range(8):                       # planta con subpasos
            dt = TS / 8
            tau_m += (tau - tau_m) * (dt / lag) if lag > 0 else (tau - tau_m)
            tau_ef = tau_m if tau_m >= 0 else reversa * tau_m
            acc = (tau_ef - mgl_real * np.sin(th) - B * w) / J
            if fric > 0:
                if abs(w) < 1e-3 and abs(acc * J) < fric:
                    w, acc = 0.0, 0.0
                else:
                    acc -= fric * np.sign(w if abs(w) > 1e-3 else acc) / J
            w += acc * dt
            th += w * dt
        t_out[i], th_out[i], rf_out[i], tau_out[i] = i * TS, np.degrees(th), rf, tau
    return t_out, th_out, rf_out, tau_out


def metricas(t, th, th0, ref):
    paso = ref - th0
    os_ = max(0.0, (th.max() - ref) / paso * 100) if paso > 0 else max(0.0, (ref - th.min()) / -paso * 100)
    fuera = np.flatnonzero(np.abs(th - ref) > 0.02 * abs(paso))
    ts = t[fuera[-1]] + TS if len(fuera) else 0.0
    i90 = np.argmax((th - th0) / paso >= 0.9)
    return os_, t[i90], ts


def main():
    ap = argparse.ArgumentParser(description="Simulador del lazo de control v6 (PID)")
    ap.add_argument("--k", nargs=3, type=float, action="append", metavar=("KP", "KI", "KD"),
                    help="ganancias (se puede repetir)")
    ap.add_argument("--w", type=float, default=-1.0, help="tau del prefiltro [s]; -1 = Kp/Ki, 0 = sin")
    ap.add_argument("--pasos", nargs="+", default=["0:10", "20:40", "40:80", "120:130"])
    ap.add_argument("--lag", type=float, default=0.05, help="retardo del motor [s]")
    ap.add_argument("--fric", type=float, default=3e-4, help="friccion de Coulomb [N m]")
    ap.add_argument("--mgl-real", type=float, default=MGL, help="mgl de la planta (error de modelo)")
    ap.add_argument("--reversa", type=float, default=1.0, help="empuje en reversa / empuje directo")
    ap.add_argument("--graficar", action="store_true")
    args = ap.parse_args()

    juegos = args.k or [[27, 27, 7.5], [60, 45, 40]]
    pasos = [tuple(float(x) for x in p.split(":")) for p in args.pasos]

    if args.graficar:
        fig, axs = plt.subplots(len(pasos), 1, figsize=(10, 2.6 * len(pasos)), squeeze=False)
    colores = ["#257de0", "#f47230", "#00b894", "#6a4ce2"]

    for j, (Kp, Ki, Kd) in enumerate(juegos):
        polos = np.roots([1, Kd + B / J, Kp, Ki])
        tw = args.w if args.w >= 0 else (Kp / Ki if Ki > 0 else 0)
        print(f"\nKp={Kp:g} Ki={Ki:g} Kd={Kd:g}  prefiltro={tw:.2f} s  polos={np.round(polos, 2)}")
        for i, (a, r) in enumerate(pasos):
            t, th, rf, _ = simular(Kp, Ki, Kd, a, r, tau_w=args.w, lag=args.lag, fric=args.fric,
                                   mgl_real=args.mgl_real, reversa=args.reversa)
            os_, tr, ts = metricas(t, th, a, r)
            print(f"  {a:g}->{r:g}: sobrepico {os_:5.1f} %   t90 {tr:4.2f} s   asent.2% {ts:5.2f} s")
            if args.graficar:
                ax = axs[i, 0]
                ax.plot(t, th, color=colores[j % 4], lw=1.6, label=f"K={Kp:g},{Ki:g},{Kd:g}")
                ax.plot(t, rf, "--", color=colores[j % 4], lw=1, alpha=0.6)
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
