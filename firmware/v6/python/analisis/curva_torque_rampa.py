"""
Curva tension -> torque del motor a partir de una rampa escalonada (comando R).

En cada escalon de PWM el pendulo se estabiliza en un angulo theta_ss donde el torque
del motor equilibra la gravedad:   tau_motor = mgl * sin(theta_ss)

Uso:
    python curva_torque_rampa.py                    -> la rampa_*.csv mas reciente
    python curva_torque_rampa.py rampa_02_....csv   -> una concreta
    python curva_torque_rampa.py --guardar          -> guarda la figura en telemetria/graficas

Salida: tabla de puntos, comparacion de modelos (incluida su capacidad de extrapolar),
constantes para el firmware (Torque2Voltage) y el torque de saturacion a 100 % PWM.
"""
import argparse
import glob
import os

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_TELEMETRIA = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "..", "telemetria"))
DIR_EXPERIMENTOS = os.path.join(DIR_TELEMETRIA, "experimentos")
DIR_GRAFICAS = os.path.join(DIR_TELEMETRIA, "graficas")

# Parametros (iguales a plantController.cpp)
MGL = 0.0107          # N m
V_ALIM = 5.3          # V a 100 % PWM

FRACCION_ESTACIONARIA = 0.5   # ultima mitad de cada escalon
PWM_VALIDACION = 55.0         # se ajusta hasta aqui y se predicen los escalones superiores

AZUL, NARANJA, AQUA, AMARILLO = "#257de0", "#f47230", "#00b894", "#f2a600"
GRIS = "#8a8a8a"


# ---------------------------------------------------------------------------
# Modelos tau(V); todos con zona muerta V0 (tau = 0 para V <= V0)
# ---------------------------------------------------------------------------
def lineal_dz(v, k, v0):
    return np.where(v > v0, k * (v - v0), 0.0)


def potencia_dz(v, a, n, v0):
    return np.where(v > v0, a * np.maximum(v - v0, 1e-12) ** n, 0.0)


def poly2_dz(v, b, c, v0):
    x = np.maximum(v - v0, 0.0)
    return np.where(v > v0, b * x + c * x ** 2, 0.0)


def cuadratico_dz(v, a, v0):
    return np.where(v > v0, a * (v - v0) ** 2, 0.0)


MODELOS = {
    "lineal_dz":     (lineal_dz,     [0.004, 0.7],         "k·(V−V0)"),
    "potencia_dz":   (potencia_dz,   [0.004, 1.2, 0.7],    "a·(V−V0)^n"),
    "poly2_dz":      (poly2_dz,      [0.003, 0.0003, 0.7], "b·(V−V0)+c·(V−V0)²"),
    "cuadratico_dz": (cuadratico_dz, [0.001, 0.5],         "a·(V−V0)²"),
}
COLORES = {"lineal_dz": AZUL, "potencia_dz": NARANJA, "poly2_dz": AQUA, "cuadratico_dz": AMARILLO}


def resolver_archivo(arg):
    if arg is None:
        archivos = glob.glob(os.path.join(DIR_EXPERIMENTOS, "rampa_*.csv"))
        if not archivos:
            raise SystemExit(f"No hay rampa_*.csv en {DIR_EXPERIMENTOS}")
        return max(archivos, key=os.path.getmtime)
    for ruta in (arg, os.path.join(DIR_EXPERIMENTOS, arg)):
        if os.path.exists(ruta):
            return ruta
    raise SystemExit(f"No se encontro {arg}")


def puntos_estacionarios(ruta):
    d = pd.read_csv(ruta)
    d["Angulo"] = d["Angulo_Grados"].where(d["Angulo_Grados"] < 270, d["Angulo_Grados"] - 360)
    pwm = d["PWM_Porcentaje"].round(2).to_numpy()
    bordes = np.concatenate(([0], np.flatnonzero(np.diff(pwm) != 0) + 1, [len(d)]))
    filas = []
    for i0, i1 in zip(bordes[:-1], bordes[1:]):
        seg = d.iloc[i0:i1]
        t0, t1 = seg["Tiempo_s"].iloc[0], seg["Tiempo_s"].iloc[-1]
        if t1 - t0 < 1.0:
            continue
        est = seg[seg["Tiempo_s"] >= t1 - FRACCION_ESTACIONARIA * (t1 - t0)]["Angulo"]
        filas.append({"PWM": pwm[i0], "theta": est.mean(), "theta_std": est.std()})
    p = pd.DataFrame(filas)
    p["V"] = p["PWM"] / 100.0 * V_ALIM
    p["tau"] = MGL * np.sin(np.radians(p["theta"]))
    # incertidumbre del torque por el ruido del angulo: d(tau) = mgl cos(theta) d(theta)
    p["tau_std"] = MGL * np.abs(np.cos(np.radians(p["theta"]))) * np.radians(p["theta_std"])
    return p


def ajustar(f, p0, V, T):
    par, _ = curve_fit(f, V, T, p0=p0, maxfev=50000)
    return par


def main():
    ap = argparse.ArgumentParser(description="Curva tension-torque desde una rampa")
    ap.add_argument("archivo", nargs="?")
    ap.add_argument("--guardar", action="store_true")
    args = ap.parse_args()

    ruta = resolver_archivo(args.archivo)
    p = puntos_estacionarios(ruta)
    V, T = p["V"].to_numpy(), p["tau"].to_numpy()
    pwm_max_ensayo = p["PWM"].max()

    print(f"\nArchivo: {os.path.basename(ruta)}   (mgl = {MGL} N·m, V_alim = {V_ALIM} V)\n")
    print(f"{'PWM %':>6} {'V':>6} {'theta °':>8} {'tau mN·m':>9}")
    for _, r in p.iterrows():
        print(f"{r.PWM:6.1f} {r.V:6.3f} {r.theta:8.2f} {r.tau * 1e3:9.3f}")

    # ---- ajuste y validacion de extrapolacion ----
    m_val = p["PWM"] <= PWM_VALIDACION
    resultados = {}
    print(f"\n{'modelo':<14} {'RMSE':>8} {'err. extrap.':>13} {'tau(100%)':>10}  parametros")
    print(f"{'':<14} {'mN·m':>8} {'(>' + format(PWM_VALIDACION, 'g') + '%) mN·m':>13} {'mN·m':>10}")
    for nombre, (f, p0, _) in MODELOS.items():
        par = ajustar(f, p0, V, T)
        rmse = np.sqrt(np.mean((T - f(V, *par)) ** 2))
        par_v = ajustar(f, p0, V[m_val], T[m_val])
        err_ext = np.sqrt(np.mean((T[~m_val] - f(V[~m_val], *par_v)) ** 2)) if (~m_val).any() else np.nan
        tau_sat = float(f(np.array([V_ALIM]), *par)[0])
        fisico = par[-1] > 0     # zona muerta negativa no tiene sentido fisico
        tau_sat_v = float(f(np.array([V_ALIM]), *par_v)[0])
        resultados[nombre] = dict(par=par, rmse=rmse, err_ext=err_ext, tau_sat=tau_sat,
                                  tau_sat_v=tau_sat_v, fisico=fisico)
        nota = "" if fisico else "  <- V0 < 0: descartado"
        print(f"{nombre:<14} {rmse * 1e3:8.3f} {err_ext * 1e3:13.3f} {tau_sat * 1e3:10.2f}  "
              f"{np.array2string(par, precision=5)}{nota}")

    validos = {k: v for k, v in resultados.items() if v["fisico"]}
    sats = np.array([v["tau_sat"] for v in validos.values()])
    sats_v = np.array([v["tau_sat_v"] for v in validos.values() if v["par"][-1] > 0])

    # ---- modelo recomendado: lineal con zona muerta ----
    k, v0 = resultados["lineal_dz"]["par"]
    tau_sat = resultados["lineal_dz"]["tau_sat"]
    print("\n" + "=" * 64)
    print(" MODELO RECOMENDADO PARA EL FIRMWARE: lineal con zona muerta")
    print("=" * 64)
    print(f"  tau = K_TORQUE * (V - V_DZ)          para V > V_DZ")
    print(f"  V   = V_DZ + tau / K_TORQUE          (Torque2Voltage)")
    print(f"  K_TORQUE   = {k:.5f} N·m/V")
    print(f"  V_DZ       = {v0:.4f} V   ({v0 / V_ALIM * 100:.1f} % PWM)")
    print(f"  TORQUE_SAT = {tau_sat:.5f} N·m  (a 100 % PWM = {V_ALIM} V, extrapolado desde {pwm_max_ensayo:g} %)")
    print(f"  Rango de tau(100%) entre modelos fisicos: {sats.min() * 1e3:.1f} – {sats.max() * 1e3:.1f} mN·m")
    print(f"  (ajustando solo hasta {PWM_VALIDACION:g} %: {sats_v.min() * 1e3:.1f} – {sats_v.max() * 1e3:.1f} mN·m"
          f" -> los datos se curvan un poco hacia arriba al final)")
    print(f"  Torque maximo medible estaticamente = mgl = {MGL * 1e3:.1f} mN·m "
          f"(se alcanza a ~{(v0 + MGL / k) / V_ALIM * 100:.0f} % PWM)")
    print("=" * 64)

    # ---- graficas ----
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 9), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 1.2]})
    v_dat = np.linspace(0, V[-1], 300)
    v_ext = np.linspace(V[-1], V_ALIM, 200)
    for nombre, r in resultados.items():
        f = MODELOS[nombre][0]
        estilo = dict(color=COLORES[nombre], lw=2.2 if nombre == "lineal_dz" else 1.4,
                      alpha=1.0 if r["fisico"] else 0.45)
        etiqueta = f"{nombre}: {MODELOS[nombre][2]}   τ(100%) = {r['tau_sat'] * 1e3:.1f} mN·m"
        if not r["fisico"]:
            etiqueta += " (V0<0, descartado)"
        ax1.plot(v_dat, f(v_dat, *r["par"]) * 1e3, label=etiqueta, **estilo)
        ax1.plot(v_ext, f(v_ext, *r["par"]) * 1e3, "--", **estilo)
        ax2.plot(V, (T - f(V, *r["par"])) * 1e3, "o-", ms=4, color=estilo["color"],
                 lw=1, alpha=estilo["alpha"])

    ax1.errorbar(V, T * 1e3, yerr=p["tau_std"] * 1e3, fmt="o", ms=7, color="#222222",
                 mfc="white", mew=1.5, zorder=5, label="Medido: mgl·sin(θ_ss)")
    ax1.axhline(MGL * 1e3, color=GRIS, lw=1, ls=":")
    ax1.text(0.05, MGL * 1e3, " mgl (límite estático, θ = 90°)", va="bottom", fontsize=8, color="#555555")
    ax1.axvspan(V[-1], V_ALIM, color=GRIS, alpha=0.08, lw=0)
    ax1.text(V_ALIM - 0.05, 1.0, "extrapolación", ha="right", fontsize=9, color="#555555")
    ax1.plot([V_ALIM], [tau_sat * 1e3], "s", ms=9, color=AZUL, zorder=6)
    ax1.annotate(f"TORQUE_SAT ≈ {tau_sat * 1e3:.1f} mN·m", (V_ALIM, tau_sat * 1e3),
                 xytext=(-10, 10), textcoords="offset points", ha="right", fontsize=10)

    ax1.set_ylabel("Torque [mN·m]")
    ax1.set_title(f"Curva V→τ del motor  ({os.path.basename(ruta)})", loc="left", fontsize=11)
    ax1.legend(loc="upper left", fontsize=8.5, frameon=False)
    ax2.axhline(0, color=GRIS, lw=1)
    ax2.set_ylabel("Residuo [mN·m]")
    ax2.set_xlabel("Tensión [V]   (PWM% · 5.3 V / 100)")

    sec = ax1.secondary_xaxis("top", functions=(lambda v: v / V_ALIM * 100, lambda q: q * V_ALIM / 100))
    sec.set_xlabel("PWM [%]")
    for ax in (ax1, ax2):
        ax.grid(True, color="#dddddd", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()

    if args.guardar:
        os.makedirs(DIR_GRAFICAS, exist_ok=True)
        salida = os.path.join(DIR_GRAFICAS, "curva_torque_" + os.path.splitext(os.path.basename(ruta))[0] + ".png")
        fig.savefig(salida, dpi=150, bbox_inches="tight")
        print(f"\nGuardado: {salida}")
    plt.show()


if __name__ == "__main__":
    main()
