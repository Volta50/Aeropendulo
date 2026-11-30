"""
Visualiza un CSV de experimento guardado por communicate.py (rampa, secuencia F, ...).

Uso:
    python visualizar_experimento.py                     -> el experimento mas reciente
    python visualizar_experimento.py rampa_02_....csv    -> uno concreto (nombre o ruta)
    python visualizar_experimento.py --guardar           -> ademas guarda PNG en telemetria/graficas

Graficas (eje de tiempo compartido):
    1) Angulo [°] (y referencia si la hay). En rampas: media de estado estacionario de cada escalon.
    2) PWM [%]
    3) Velocidad angular Gyr_Z [rad/s]

En rampas, ademas:
    4) Curva Torque2Voltage del firmware (V = V_DZ + tau/K_TORQUE) contra los puntos medidos
       tau = mgl*sin(theta_ss), con el ajuste lineal de ESTE ensayo para comparar.
    5) Tabla por escalon: tau medido, tension/PWM que pediria el firmware para ese tau y el error.
"""
import argparse
import glob
import os

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_TELEMETRIA = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "telemetria"))
DIR_EXPERIMENTOS = os.path.join(DIR_TELEMETRIA, "experimentos")
DIR_GRAFICAS = os.path.join(DIR_TELEMETRIA, "graficas")

# ---------------------------------------------------------------------------
# Constantes del firmware (deben coincidir con plantController.cpp)
# ---------------------------------------------------------------------------
MGL = 0.0107                    # N m
V_ALIM = 5.3                    # V a 100 % PWM
K_TORQUE = 0.00375              # N m / V
V_DZ = 0.699                    # V
TAU_TRANSICION_DZ = 0.0002      # N m
TORQUE_SAT = K_TORQUE * (V_ALIM - V_DZ)

# Paleta categorica (orden fijo)
AZUL, NARANJA, AQUA, VIOLETA = "#257de0", "#f47230", "#00b894", "#6a4ce2"
GRIS = "#8a8a8a"

# Fraccion final de cada escalon que se toma como estado estacionario
FRACCION_ESTACIONARIA = 0.5


# ---------------------------------------------------------------------------
# Modelo del motor (copia de Torque2Voltage / Voltage2Torque del firmware)
# ---------------------------------------------------------------------------
def torque2voltage(tau):
    t = np.abs(tau)
    v = np.where(t >= TAU_TRANSICION_DZ,
                 V_DZ + t / K_TORQUE,
                 t * (V_DZ + TAU_TRANSICION_DZ / K_TORQUE) / TAU_TRANSICION_DZ)
    return np.sign(tau) * v


def lineal_dz(v, k, v0):
    return np.where(v > v0, k * (v - v0), 0.0)


# ---------------------------------------------------------------------------
# Datos
# ---------------------------------------------------------------------------
def resolver_archivo(arg):
    if arg is None:
        archivos = glob.glob(os.path.join(DIR_EXPERIMENTOS, "*.csv"))
        if not archivos:
            raise SystemExit(f"No hay experimentos en {DIR_EXPERIMENTOS}")
        return max(archivos, key=os.path.getmtime)
    if os.path.exists(arg):
        return arg
    ruta = os.path.join(DIR_EXPERIMENTOS, arg)
    if os.path.exists(ruta):
        return ruta
    raise SystemExit(f"No se encontro {arg}")


def cargar(ruta):
    d = pd.read_csv(ruta)
    # Rango continuo -90..270 (igual que el firmware): 359.6 -> -0.4, 180 sigue siendo 180
    d["Angulo"] = d["Angulo_Grados"].where(d["Angulo_Grados"] < 270, d["Angulo_Grados"] - 360)
    ref = d["Referencia"]
    d["Ref"] = ref.where(~(ref >= 270), ref - 360)
    return d


def escalones(d):
    """DataFrame con un renglon por segmento de PWM constante y su estado estacionario."""
    pwm = d["PWM_Porcentaje"].round(2).to_numpy()
    cortes = np.flatnonzero(np.diff(pwm) != 0) + 1
    bordes = np.concatenate(([0], cortes, [len(d)]))
    filas = []
    for i0, i1 in zip(bordes[:-1], bordes[1:]):
        seg = d.iloc[i0:i1]
        t0, t1 = seg["Tiempo_s"].iloc[0], seg["Tiempo_s"].iloc[-1]
        if t1 - t0 < 1.0:          # descarta segmentos cortisimos (p. ej. el final)
            continue
        ta = t1 - FRACCION_ESTACIONARIA * (t1 - t0)
        est = seg[seg["Tiempo_s"] >= ta]["Angulo"]
        filas.append(dict(PWM=pwm[i0], t0=t0, t1=t1, ta=ta, theta=est.mean(), theta_std=est.std()))
    e = pd.DataFrame(filas)
    if e.empty:
        return e
    e["V"] = e["PWM"] / 100.0 * V_ALIM
    e["tau"] = MGL * np.sin(np.radians(e["theta"]))
    e["V_fw"] = torque2voltage(e["tau"].to_numpy())       # lo que pediria el firmware
    e["PWM_fw"] = e["V_fw"] / V_ALIM * 100.0
    return e


# ---------------------------------------------------------------------------
# Graficas
# ---------------------------------------------------------------------------
def estilo(ax):
    ax.grid(True, color="#dddddd", lw=0.6)
    ax.spines[["top", "right"]].set_visible(False)


def series_tiempo(ax1, ax2, ax3, d, e, nombre):
    t = d["Tiempo_s"]
    ax1.plot(t, d["Angulo"], color=AZUL, lw=1.2, label="Ángulo")
    if d["Ref"].notna().any():
        ax1.plot(t, d["Ref"], "--", color=NARANJA, lw=1.5, label="Referencia")

    if e is not None and not e.empty:
        for _, r in e.iterrows():
            ax1.axvspan(r.ta, r.t1, color=AQUA, alpha=0.12, lw=0)
            ax1.hlines(r.theta, r.ta, r.t1, color=AQUA, lw=2.5)
            ax1.annotate(f"{r.PWM:g}%\n{r.theta:.1f}°", (r.t1, r.theta), xytext=(-4, 6),
                         textcoords="offset points", ha="right", fontsize=8, color="#333333")
        ax1.plot([], [], color=AQUA, lw=2.5, label=f"Media estacionaria (último {FRACCION_ESTACIONARIA:.0%})")

    ax2.plot(t, d["PWM_Porcentaje"], color=NARANJA, lw=1.4)
    ax3.plot(t, d["Gyr_Z"], color=VIOLETA, lw=0.8)

    ax1.set_ylabel("Ángulo [°]")
    ax2.set_ylabel("PWM [%]")
    ax3.set_ylabel("Gyr_Z [rad/s]")
    ax3.set_xlabel("Tiempo [s]")
    ax1.legend(loc="upper left", frameon=False)
    ax1.set_title(nombre, fontsize=11, loc="left")
    for ax in (ax1, ax2, ax3):
        estilo(ax)


def curva_torque2voltage(ax, e):
    """Torque [mN·m] (entrada) -> tension [V] (salida), como Torque2Voltage del firmware."""
    tau_med_max = e["tau"].max()

    # Curva del firmware: solida en el rango medido, discontinua en la extrapolacion
    tau_dat = np.linspace(0, tau_med_max, 300)
    tau_ext = np.linspace(tau_med_max, TORQUE_SAT, 100)
    ax.plot(tau_dat * 1e3, torque2voltage(tau_dat), color=AZUL, lw=2.2,
            label="Firmware: V = V_DZ + τ / K_TORQUE")
    ax.plot(tau_ext * 1e3, torque2voltage(tau_ext), "--", color=AZUL, lw=2.2)

    # Ajuste lineal con zona muerta de ESTE ensayo (para ver si el firmware sigue valiendo)
    try:
        (k, v0), _ = curve_fit(lineal_dz, e["V"], e["tau"], p0=[0.004, 0.7], maxfev=20000)
        tau_sat_e = k * (V_ALIM - v0)
        tau_fit = np.linspace(0, tau_sat_e, 300)
        ax.plot(tau_fit * 1e3, v0 + tau_fit / k, ":", color=NARANJA, lw=1.8,
                label=f"Ajuste de este ensayo: K={k:.5f}, V_DZ={v0:.3f} V")
    except (RuntimeError, ValueError):
        k = v0 = tau_sat_e = np.nan

    ax.plot(e["tau"] * 1e3, e["V"], "o", ms=7, color="#222222", mfc="white", mew=1.5, zorder=5,
            label="Medido: (mgl·sin θ_ss, V aplicado)")
    for _, r in e.iterrows():
        ax.annotate(f"{r.PWM:g}%", (r.tau * 1e3, r.V), xytext=(6, -3), textcoords="offset points",
                    fontsize=7.5, color="#555555")

    # Referencias: zona muerta, limite estatico mgl y saturacion
    ax.axhline(V_DZ, color=GRIS, lw=1, ls=":")
    ax.text(TORQUE_SAT * 1e3, V_DZ, "V_DZ ", ha="right", va="bottom", fontsize=8, color="#555555")
    ax.axvline(MGL * 1e3, color=GRIS, lw=1, ls=":")
    ax.text(MGL * 1e3, 0.15, " mgl (θ = 90°)", fontsize=8, color="#555555")
    ax.axvspan(tau_med_max * 1e3, TORQUE_SAT * 1e3, color=GRIS, alpha=0.08, lw=0)
    ax.plot([TORQUE_SAT * 1e3], [V_ALIM], "s", ms=9, color=AZUL, zorder=6)
    ax.annotate("TORQUE_SAT", (TORQUE_SAT * 1e3, V_ALIM), xytext=(-8, -4),
                textcoords="offset points", ha="right", va="top", fontsize=9)

    texto = (f"Constantes del firmware\n"
             f"K_TORQUE   = {K_TORQUE:.5f} N·m/V\n"
             f"V_DZ       = {V_DZ:.3f} V  ({V_DZ / V_ALIM * 100:.1f} % PWM)\n"
             f"TORQUE_SAT = {TORQUE_SAT * 1e3:.2f} mN·m  (100 %)\n"
             f"Transición = {TAU_TRANSICION_DZ * 1e3:.1f} mN·m")
    if np.isfinite(tau_sat_e):
        texto += f"\n\nEste ensayo: τ(100 %) = {tau_sat_e * 1e3:.2f} mN·m"
    ax.text(0.98, 0.03, texto, transform=ax.transAxes, ha="right", va="bottom", multialignment="left",
            family="monospace",
            fontsize=8, bbox=dict(boxstyle="round,pad=0.5", fc="white", ec="#cccccc"))

    ax.set_xlim(0, TORQUE_SAT * 1e3 * 1.04)
    ax.set_ylim(0, V_ALIM * 1.08)
    ax.set_xlabel("Torque pedido τ [mN·m]")
    ax.set_ylabel("Tensión [V]")
    ax.set_title("Torque2Voltage", fontsize=11, loc="left")
    sec = ax.secondary_yaxis("right", functions=(lambda v: v / V_ALIM * 100, lambda q: q * V_ALIM / 100))
    sec.set_ylabel("PWM [%]")
    ax.legend(loc="upper left", fontsize=8, frameon=False)
    estilo(ax)


def tabla_valores(ax, e):
    ax.axis("off")
    cols = ["PWM %", "θ_ss °", "τ mN·m", "V_fw V", "PWM_fw %", "Δ PWM"]
    filas = [[f"{r.PWM:g}", f"{r.theta:.1f}", f"{r.tau * 1e3:.2f}", f"{r.V_fw:.2f}",
              f"{r.PWM_fw:.1f}", f"{r.PWM_fw - r.PWM:+.1f}"] for _, r in e.iterrows()]
    tb = ax.table(cellText=filas, colLabels=cols, loc="upper center", cellLoc="center")
    tb.auto_set_font_size(False)
    tb.set_fontsize(8)
    tb.scale(1, 1.15)
    for (fila, _), celda in tb.get_celld().items():
        celda.set_edgecolor("#dddddd")
        if fila == 0:
            celda.set_text_props(weight="bold")
            celda.set_facecolor("#f2f2f2")
    ax.set_title("PWM que pediría el firmware para el τ medido (Δ = firmware − aplicado)",
                 fontsize=9, loc="left")


def imprimir_tabla(e):
    print(f"\n{'PWM %':>6} {'theta °':>8} {'std °':>6} {'tau mN·m':>9} {'V_fw':>6} {'PWM_fw %':>9} {'dPWM':>6}")
    for _, r in e.iterrows():
        print(f"{r.PWM:6.1f} {r.theta:8.2f} {r.theta_std:6.2f} {r.tau * 1e3:9.3f} "
              f"{r.V_fw:6.3f} {r.PWM_fw:9.1f} {r.PWM_fw - r.PWM:+6.1f}")
    activos = e[e["tau"] > TAU_TRANSICION_DZ]
    if not activos.empty:
        rms = np.sqrt(np.mean((activos["PWM_fw"] - activos["PWM"]) ** 2))
        print(f"\nError RMS del modelo del firmware (fuera de la zona muerta): {rms:.2f} % PWM")
    print(f"Firmware: K_TORQUE={K_TORQUE} N·m/V, V_DZ={V_DZ} V, TORQUE_SAT={TORQUE_SAT * 1e3:.2f} mN·m")


def main():
    ap = argparse.ArgumentParser(description="Visualizador de experimentos")
    ap.add_argument("archivo", nargs="?", help="CSV (por defecto, el mas reciente de telemetria/experimentos)")
    ap.add_argument("--guardar", action="store_true", help="guardar PNG en telemetria/graficas")
    args = ap.parse_args()

    ruta = resolver_archivo(args.archivo)
    nombre = os.path.basename(ruta)
    d = cargar(ruta)
    t = d["Tiempo_s"]
    dt = np.median(np.diff(t))
    print(f"{nombre}: {len(d)} muestras, {t.iloc[-1]:.1f} s, {1 / dt:.0f} Hz")

    e = escalones(d) if nombre.startswith("rampa") else None
    hay_curva = e is not None and len(e) >= 3 and (e["tau"] > TAU_TRANSICION_DZ).sum() >= 2

    if hay_curva:
        fig = plt.figure(figsize=(18, 10))
        gs = fig.add_gridspec(3, 2, width_ratios=[1.7, 1], height_ratios=[3, 1.5, 1.5])
        ax1 = fig.add_subplot(gs[0, 0])
        ax2 = fig.add_subplot(gs[1, 0], sharex=ax1)
        ax3 = fig.add_subplot(gs[2, 0], sharex=ax1)
        ax_curva = fig.add_subplot(gs[0, 1])
        ax_tabla = fig.add_subplot(gs[1:, 1])
        series_tiempo(ax1, ax2, ax3, d, e, nombre)
        curva_torque2voltage(ax_curva, e)
        tabla_valores(ax_tabla, e)
        imprimir_tabla(e)
    else:
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(12, 9),
                                            gridspec_kw={"height_ratios": [3, 1.5, 1.5]})
        series_tiempo(ax1, ax2, ax3, d, e, nombre)
        if e is not None and not e.empty:
            imprimir_tabla(e)

    fig.tight_layout()

    if args.guardar:
        os.makedirs(DIR_GRAFICAS, exist_ok=True)
        salida = os.path.join(DIR_GRAFICAS, os.path.splitext(nombre)[0] + ".png")
        fig.savefig(salida, dpi=150, bbox_inches="tight")
        print(f"\nGuardado: {salida}")
    plt.show()


if __name__ == "__main__":
    main()
