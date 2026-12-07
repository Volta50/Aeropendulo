"""
Graficas de ensayos del aeropendulo (PID por dinamica inversa).

Por cada CSV genera:
  1) <nombre>_completo.png : ensayo completo (angulo vs referencia, velocidad
     con giroscopio y con encoder, error, torque y PWM).
  2) <nombre>_zoom.png     : zoom a los cambios de referencia (areas de interes).
Ademas imprime sobreimpulso, tiempo de subida y tiempo de establecimiento.

Uso:  python graficas_aeropendulo.py
      (editar ARCHIVOS y VENTANAS_ZOOM segun los ensayos)
Requiere: numpy, pandas, matplotlib
"""
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path

# ----------------------------- CONFIGURACION --------------------------------
ARCHIVOS = {
    "perfilAgresivo_10_90_10": "perfilAgresivo_10_90_10.csv",
    "perfilTriangular": "perfilTriangular.csv",
}
# Ventanas de zoom (t_ini, t_fin) en segundos, una por cada area de interes
VENTANAS_ZOOM = {
    "perfilAgresivo_10_90_10": [(4.8, 8.0), (9.8, 13.0)],      # subida 10->90 y bajada 90->10
    "perfilTriangular": [(4.8, 9.8), (17.8, 27.8)],            # primer escalon y zona del pico en 90
}
# Gyr_Z en rad/s. Segun los datos, su signo es opuesto al del encoder
# (correlacion negativa con d(theta)/dt): se invierte para compararlos.
SIGNO_GIRO = -1.0
GIRO_EN_RAD_S = True          # False si el firmware lo entrega ya en grados/s
VENTANA_DERIV = 0.05          # s, semi-ancho de la derivada central del encoder
BANDA_ESTABLECIMIENTO = 0.02  # 2 % del escalon
SALIDA = Path("graficas")
# -----------------------------------------------------------------------------

AZUL, NARANJA, GRIS, VERDE = "#0072B2", "#D55E00", "#555555", "#009E73"
plt.rcParams.update({
    "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.alpha": 0.25, "grid.linewidth": 0.6,
    "axes.titlesize": 10.5, "axes.titleweight": "bold", "legend.frameon": False,
})


def cargar(ruta):
    d = pd.read_csv(ruta)
    ang = d["Angulo_Grados"].to_numpy(float)
    ang = np.where(ang > 180, ang - 360, ang)          # el encoder da 0-360: se quita el salto
    d["theta"] = ang
    d["ref"] = d["Referencia"]
    d["error"] = d["ref"] - d["theta"]
    d["w_giro"] = SIGNO_GIRO * d["Gyr_Z"] * (np.degrees(1) if GIRO_EN_RAD_S else 1.0)

    # velocidad del encoder: derivada central sobre malla uniforme (el dt real no es fijo)
    t = d["Tiempo_s"].to_numpy()
    dt = 0.005
    tg = np.arange(t[0], t[-1], dt)
    ag = np.interp(tg, t, ang)
    k = max(1, int(round(VENTANA_DERIV / dt)))
    w = np.full_like(ag, np.nan)
    w[k:-k] = (ag[2 * k:] - ag[:-2 * k]) / (tg[2 * k:] - tg[:-2 * k])
    d["w_enc"] = np.interp(t, tg, w)
    return d


def metricas(d, nombre):
    """Sobreimpulso, t. subida (10-90 %) y t. establecimiento (2 %) en cada cambio de referencia."""
    t, th, ref = d["Tiempo_s"].to_numpy(), d["theta"].to_numpy(), d["ref"].to_numpy()
    idx = np.flatnonzero(np.diff(ref) != 0) + 1
    fin = np.r_[idx[1:], len(t)]
    print(f"\n{nombre}")
    print(f"{'t_cambio[s]':>11} {'ref0->ref1':>12} {'t_sub[s]':>9} {'Mp[%]':>7} {'t_est[s]':>9} {'e_ss[°]':>8}")
    for i0, i1 in zip(idx, fin):
        r0, r1 = ref[i0 - 1], ref[i0]
        s = r1 - r0
        tt, yy = t[i0:i1] - t[i0], th[i0:i1]
        f = (yy - r0) / s                                  # respuesta normalizada
        def cruce(nivel):
            j = np.flatnonzero(f >= nivel)
            return tt[j[0]] if len(j) else np.nan
        t_sub = cruce(0.9) - cruce(0.1)
        mp = max(0.0, (f.max() - 1) * 100)
        fuera = np.flatnonzero(np.abs(f - 1) > BANDA_ESTABLECIMIENTO)
        t_est = tt[fuera[-1]] if len(fuera) and fuera[-1] < len(tt) - 1 else (0.0 if not len(fuera) else np.nan)
        ess = np.mean(r1 - yy[-max(5, len(yy) // 10):])
        print(f"{t[i0]:11.2f} {r0:5.0f}->{r1:<5.0f} {t_sub:9.2f} {mp:7.1f} {t_est:9.2f} {ess:8.2f}")


def figura(d, titulo, t_ini=None, t_fin=None):
    m = np.ones(len(d), bool) if t_ini is None else (d["Tiempo_s"] >= t_ini) & (d["Tiempo_s"] <= t_fin)
    s = d[m]
    t = s["Tiempo_s"]
    fig, ax = plt.subplots(5, 1, figsize=(11, 12), sharex=True,
                           gridspec_kw={"height_ratios": [2.2, 1.8, 1, 1.1, 1.1]})

    ax[0].step(t, s["ref"], where="post", color=GRIS, ls="--", lw=1.6, label="Referencia")
    ax[0].plot(t, s["theta"], color=AZUL, lw=1.8, label="Ángulo (encoder)")
    ax[0].set_ylabel("Ángulo [°]")
    ax[0].set_title("Posición angular: encoder vs referencia")
    ax[0].legend(loc="upper right", ncol=2)

    ax[1].plot(t, s["w_giro"], color=NARANJA, lw=1.1, alpha=0.9, label="Giroscopio (−Gyr_Z)")
    ax[1].plot(t, s["w_enc"], color=AZUL, lw=1.6, label="dθ/dt del encoder")
    ax[1].axhline(0, color=GRIS, lw=0.6)
    # los picos de un solo muestreo del giroscopio (ruido/I2C) aplastan la escala: se limita el eje
    lim = 1.5 * np.nanpercentile(np.abs(s["w_enc"]), 99.5) + 10
    ax[1].set_ylim(-lim, lim)
    ax[1].set_ylabel("Velocidad [°/s]")
    ax[1].set_title("Velocidad angular: giroscopio vs derivada del encoder (picos del giroscopio recortados)")
    ax[1].legend(loc="upper right", ncol=2)

    ax[2].plot(t, s["error"], color=NARANJA, lw=1.4)
    ax[2].axhline(0, color=GRIS, lw=0.6)
    ax[2].set_ylabel("Error [°]")
    ax[2].set_title("Error de seguimiento (referencia − ángulo)")

    ax[3].plot(t, s["Torque_Calc_Nm"] * 1e3, color=GRIS, lw=1.0, alpha=0.8, label="Torque calculado")
    ax[3].plot(t, s["Torque_Sat_Nm"] * 1e3, color=VERDE, lw=1.6, label="Torque saturado")
    ax[3].set_ylabel("Torque [mN·m]")
    ax[3].set_title("Torque del controlador (dinámica inversa + PID)")
    ax[3].legend(loc="upper right", ncol=2)

    ax[4].plot(t, s["PWM_Porcentaje"], color=AZUL, lw=1.5)
    ax[4].set_ylabel("PWM [%]")
    ax[4].set_xlabel("Tiempo [s]")
    ax[4].set_title("Esfuerzo de control (PWM)")

    fig.suptitle(titulo, fontsize=13, fontweight="bold", y=0.995)
    fig.tight_layout()
    return fig


def main():
    SALIDA.mkdir(exist_ok=True)
    for nombre, ruta in ARCHIVOS.items():
        d = cargar(ruta)
        metricas(d, nombre)
        figura(d, f"Ensayo {nombre}").savefig(SALIDA / f"{nombre}_completo.eps", dpi=200)
        for k, (a, b) in enumerate(VENTANAS_ZOOM.get(nombre, []), 1):
            figura(d, f"{nombre} - zoom {a:g}-{b:g} s", a, b).savefig(SALIDA / f"{nombre}_zoom{k}.eps", dpi=200)
    plt.show()


if __name__ == "__main__":
    main()
