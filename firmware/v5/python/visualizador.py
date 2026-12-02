"""
Visualizador en tiempo real (lee el CSV que escribe communicate.py).

Uso:
    1) Ejecuta communicate.py (es el unico que abre el puerto COM).
    2) En otra terminal:  python visualizador.py
       Opciones:  python visualizador.py [archivo.csv] [--ventana 10] [--fps 30]

Sin argumento toma el registro_datos_*.csv mas reciente de telemetria/registros y, si
empieza una captura nueva, cambia solo al archivo nuevo.

Paneles (tiempo relativo: 0 = ultima muestra):
    1) Angulo real y referencia [°]
    2) Torque [mN·m]: comandado por el PID (antes de saturar), aplicado (modelo del motor con el
       PWM ya saturado) y gravitacional mgl·sin(θ). Lineas punteadas: ±TORQUE_SAT.
    3) PWM [%]
    4) Gyr_Z [rad/s]

Rendimiento: el eje x es fijo (-ventana..0), asi que solo se redibujan las lineas (blitting);
la figura completa solo se redibuja cuando cambian los limites del eje y.
"""
import argparse
import glob
import math
import os
import time

import numpy as np
import matplotlib.pyplot as plt

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_REGISTROS = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "telemetria", "registros"))

MAX_PUNTOS_DIBUJO = 1500      # decimacion por serie
BYTES_INICIALES = 400_000     # al abrir un archivo grande, solo se lee el final
SALTO_MAX_S = 2.0             # salto de timestamp mayor que esto = discontinuidad (reset del ESP32)

# Constantes del firmware (plantController.cpp)
MGL = 0.0107
TORQUE_SAT = 0.00375 * (5.3 - 0.699)

NOMBRES_ESTADO = {0: "—", 1: "escalón", 2: "rampa", 3: "rampa desc.", 4: "rampa asc/desc", 5: "secuencia F"}

# Paleta categorica (orden fijo)
AZUL, NARANJA, AQUA, AMARILLO, VIOLETA = "#257de0", "#f47230", "#00b894", "#f2a600", "#6a4ce2"
GRIS = "#8a8a8a"

# Columnas que se leen (nombre en el CSV -> clave interna)
COLUMNAS = {
    "Timestamp_us": "ts", "Angulo_Grados": "ang", "Referencia": "ref", "PWM_Porcentaje": "pwm",
    "Gyr_Z": "gz", "Tau_cmd": "tcmd", "Tau_aplicado": "tap", "Estado": "est",
}
SERIES = ["t", "ang", "ref", "pwm", "gz", "tcmd", "tap", "tgrav", "est"]


class LectorCSV:
    """Sigue (tail) un CSV que otro proceso esta escribiendo; guarda la ventana en arrays numpy."""

    def __init__(self, ruta_fija=None, ventana_s=10.0):
        self.ruta_fija = ruta_fija
        self.ventana = ventana_s
        self.ruta = None
        self.f = None
        self.ultima_busqueda = 0.0
        self.tasa_hz = float("nan")
        self._vaciar()

    def _vaciar(self):
        self.d = {k: np.empty(0) for k in SERIES}
        self.resto = b""
        self.ts_last = None
        self.t_acum = 0.0

    def _buscar_ruta(self):
        if self.ruta_fija:
            return self.ruta_fija if os.path.exists(self.ruta_fija) else None
        archivos = glob.glob(os.path.join(DIR_REGISTROS, "registro_datos_*.csv"))
        return max(archivos, key=os.path.getmtime) if archivos else None

    def _abrir(self, ruta):
        if self.f:
            self.f.close()
        self._vaciar()
        self.f = open(ruta, "rb")
        self.ruta = ruta
        cab = self.f.readline().decode(errors="ignore").strip().split(",")
        self.n_cols = len(cab)
        self.idx = {COLUMNAS[c]: i for i, c in enumerate(cab) if c in COLUMNAS}
        inicio = self.f.tell()
        tam = os.path.getsize(ruta)
        if tam - inicio > BYTES_INICIALES:       # archivo grande: saltar al final
            self.f.seek(tam - BYTES_INICIALES)
            self.f.readline()                    # descarta la linea parcial

    def actualizar(self):
        """Lee lo nuevo. Devuelve True si llegaron datos."""
        ahora = time.time()
        if ahora - self.ultima_busqueda > 1.0:
            self.ultima_busqueda = ahora
            ruta = self._buscar_ruta()
            if ruta and ruta != self.ruta:
                self._abrir(ruta)
        if not self.f:
            return False
        datos = self.f.read()
        if not datos:
            return False
        lineas = (self.resto + datos).split(b"\n")
        self.resto = lineas.pop()                # ultima linea posiblemente incompleta
        self._procesar(lineas)
        return True

    def _procesar(self, lineas):
        filas = []
        for ln in lineas:
            campos = ln.split(b",")
            if len(campos) >= self.n_cols:
                filas.append(campos)
        if not filas:
            return
        n = len(filas)
        nan = np.full(n, np.nan)

        def col(clave):
            i = self.idx.get(clave)
            if i is None:
                return nan.copy()
            out = np.empty(n)
            for j, c in enumerate(filas):
                try:
                    out[j] = float(c[i])
                except ValueError:
                    out[j] = np.nan
            return out

        ts = col("ts")
        ok = np.isfinite(ts)
        if not ok.any():
            return
        ts = ts[ok].astype(np.int64)

        # Tiempo continuo: tolera overflow de micros() y saltos (reset del ESP32)
        prev = self.ts_last if self.ts_last is not None else ts[0]
        dts = (np.diff(np.concatenate(([prev], ts))) & 0xFFFFFFFF) / 1e6
        dts[dts > SALTO_MAX_S] = 0.004
        t = self.t_acum + np.cumsum(dts)
        self.t_acum, self.ts_last = t[-1], ts[-1]

        nuevo = {"t": t}
        for clave in ("ang", "ref", "pwm", "gz", "tcmd", "tap", "est"):
            nuevo[clave] = col(clave)[ok]
        # Rango continuo -90..270 (igual que el firmware): 359.6 -> -0.4, 180 sigue siendo 180
        for clave in ("ang", "ref"):
            a = nuevo[clave]
            nuevo[clave] = np.where(a >= 270.0, a - 360.0, a)
        nuevo["tgrav"] = MGL * np.sin(np.radians(nuevo["ang"]))

        for k in SERIES:
            self.d[k] = np.concatenate((self.d[k], nuevo[k]))
        t_all = self.d["t"]
        i0 = np.searchsorted(t_all, t_all[-1] - self.ventana)
        if i0 > 0:
            for k in SERIES:
                self.d[k] = self.d[k][i0:]
        if len(t_all) > 50:
            self.tasa_hz = 1.0 / np.median(np.diff(self.d["t"][-200:]))

    def vacio(self):
        return len(self.d["t"]) == 0


class Visor:
    def __init__(self, lector, fps):
        self.L = lector
        self.intervalo_ms = int(1000 / fps)
        self.fondo = None
        self.ultimo_ajuste = 0.0

        self.fig = plt.figure(figsize=(13, 9.5))
        gs = self.fig.add_gridspec(4, 1, height_ratios=[3, 2.2, 1.3, 1.3], hspace=0.12,
                                   left=0.07, right=0.985, top=0.93, bottom=0.06)
        self.ax_ang = self.fig.add_subplot(gs[0])
        self.ax_tau = self.fig.add_subplot(gs[1], sharex=self.ax_ang)
        self.ax_pwm = self.fig.add_subplot(gs[2], sharex=self.ax_ang)
        self.ax_gz = self.fig.add_subplot(gs[3], sharex=self.ax_ang)
        self.ejes = (self.ax_ang, self.ax_tau, self.ax_pwm, self.ax_gz)

        a = dict(animated=True)
        self.l_ang, = self.ax_ang.plot([], [], color=AZUL, lw=1.6, label="Ángulo", **a)
        self.l_ref, = self.ax_ang.plot([], [], "--", color=NARANJA, lw=1.5, label="Referencia", **a)
        self.l_tcmd, = self.ax_tau.plot([], [], color=NARANJA, lw=1.2, label="τ comandado (antes de saturar)", **a)
        self.l_tap, = self.ax_tau.plot([], [], color=AZUL, lw=1.6, label="τ aplicado (modelo, saturado)", **a)
        self.l_tgrav, = self.ax_tau.plot([], [], "--", color=AQUA, lw=1.2, label="τ gravedad mgl·sinθ", **a)
        self.l_pwm, = self.ax_pwm.plot([], [], color=AMARILLO, lw=1.3, **a)
        self.l_gz, = self.ax_gz.plot([], [], color=VIOLETA, lw=1.0, **a)
        self.lineas = [self.l_ang, self.l_ref, self.l_tcmd, self.l_tap, self.l_tgrav, self.l_pwm, self.l_gz]

        # Barra de estado (dentro del eje superior para poder hacer blit)
        self.txt_estado = self.ax_ang.text(0.0, 1.02, "", transform=self.ax_ang.transAxes, ha="left",
                                           va="bottom", family="monospace", fontsize=10, **a)
        self.txt_archivo = self.fig.text(0.985, 0.985, "", ha="right", va="top", fontsize=8, color="#666666")

        for y in (TORQUE_SAT * 1e3, -TORQUE_SAT * 1e3):
            self.ax_tau.axhline(y, color=GRIS, lw=0.9, ls=":")
        self.ax_tau.text(0.995, TORQUE_SAT * 1e3, "TORQUE_SAT ", transform=self.ax_tau.get_yaxis_transform(),
                         ha="right", va="bottom", fontsize=7.5, color="#666666")
        self.ax_tau.axhline(0, color=GRIS, lw=0.6)

        self.ax_ang.set_ylabel("Ángulo [°]")
        self.ax_tau.set_ylabel("Torque [mN·m]")
        self.ax_pwm.set_ylabel("PWM [%]")
        self.ax_gz.set_ylabel("Gyr_Z [rad/s]")
        self.ax_gz.set_xlabel("Tiempo [s]   (0 = ahora)")
        self.ax_pwm.set_ylim(-3, 103)
        self.ax_ang.set_xlim(-self.L.ventana, 0.02 * self.L.ventana)
        for ax in self.ejes:
            ax.grid(True, color="#e3e3e3", lw=0.6)
            ax.spines[["top", "right"]].set_visible(False)
        for ax in self.ejes[:-1]:
            plt.setp(ax.get_xticklabels(), visible=False)
        estilo_leyenda = dict(frameon=True, framealpha=0.85, facecolor="white", edgecolor="none")
        self.ax_ang.legend(loc="upper left", fontsize=9, ncol=2, **estilo_leyenda)
        self.ax_tau.legend(loc="lower left", fontsize=8.5, ncol=3, **estilo_leyenda)

        self.fig.canvas.mpl_connect("draw_event", self._al_dibujar)
        self.timer = self.fig.canvas.new_timer(interval=self.intervalo_ms)
        self.timer.add_callback(self._tick)
        self.timer.start()

    # --- blitting -----------------------------------------------------------------------
    def _al_dibujar(self, _evento):
        """Tras cada redibujado completo se guarda el fondo y se pintan las lineas encima."""
        try:
            self.fondo = self.fig.canvas.copy_from_bbox(self.fig.bbox)
        except AttributeError:            # backend sin blitting
            self.fondo = None
        self._pintar_animados()

    def _pintar_animados(self):
        for art in self.lineas + [self.txt_estado]:
            art.axes.draw_artist(art)

    def _tick(self):
        if not self.L.actualizar() or self.L.vacio():
            return
        self._actualizar_datos()
        ahora = time.time()
        if ahora - self.ultimo_ajuste > 0.5:
            self.ultimo_ajuste = ahora
            if self._ajustar_limites():
                self.fig.canvas.draw_idle()       # redibujado completo -> _al_dibujar
                return
        canvas = self.fig.canvas
        if self.fondo is None:
            canvas.draw_idle()
            return
        canvas.restore_region(self.fondo)
        self._pintar_animados()
        canvas.blit(self.fig.bbox)
        canvas.flush_events()

    # --- datos --------------------------------------------------------------------------
    def _actualizar_datos(self):
        d = self.L.d
        t = d["t"]
        paso = max(1, len(t) // MAX_PUNTOS_DIBUJO)
        tr = t[::paso] - t[-1]
        self.l_ang.set_data(tr, d["ang"][::paso])
        self.l_ref.set_data(tr, d["ref"][::paso])
        self.l_tcmd.set_data(tr, d["tcmd"][::paso] * 1e3)
        self.l_tap.set_data(tr, d["tap"][::paso] * 1e3)
        self.l_tgrav.set_data(tr, d["tgrav"][::paso] * 1e3)
        self.l_pwm.set_data(tr, d["pwm"][::paso])
        self.l_gz.set_data(tr, d["gz"][::paso])

        def fmt(v, f, u=""):
            return "  —  " if not np.isfinite(v) else f"{v:{f}}{u}"

        ang, ref = d["ang"][-1], d["ref"][-1]
        err = ref - ang if np.isfinite(ref) else np.nan
        est = d["est"][-1]
        est_txt = NOMBRES_ESTADO.get(int(est), str(est)) if np.isfinite(est) else "—"
        self.txt_estado.set_text(
            f"θ {fmt(ang, '7.2f', '°')}   ref {fmt(ref, '7.2f', '°')}   e {fmt(err, '+6.2f', '°')}   "
            f"PWM {fmt(d['pwm'][-1], '5.1f', '%')}   τcmd {fmt(d['tcmd'][-1] * 1e3, '+6.2f')}   "
            f"τap {fmt(d['tap'][-1] * 1e3, '+6.2f')} mN·m   {est_txt}   {fmt(self.L.tasa_hz, '.0f', ' Hz')}")
        self.txt_archivo.set_text(os.path.basename(self.L.ruta or ""))

    @staticmethod
    def _rango(series, minimo, margen=0.12):
        vals = np.concatenate([s[np.isfinite(s)] for s in series])
        if len(vals) == 0:
            return None
        lo, hi = float(vals.min()), float(vals.max())
        pad = max((hi - lo) * margen, minimo / 2)
        return lo - pad, hi + pad

    def _ajustar_limites(self):
        """Cambia los limites en y solo si los datos se salen o ocupan muy poco. True si cambio algo."""
        d = self.L.d
        cambios = False
        for ax, series, minimo in (
                (self.ax_ang, [d["ang"], d["ref"]], 4.0),
                (self.ax_tau, [d["tcmd"] * 1e3, d["tap"] * 1e3, d["tgrav"] * 1e3], 2.0),
                (self.ax_gz, [d["gz"]], 0.4)):
            r = self._rango(series, minimo)
            if r is None:
                continue
            lo, hi = ax.get_ylim()
            dentro = r[0] >= lo and r[1] <= hi
            holgado = (r[1] - r[0]) < 0.4 * (hi - lo)
            if not dentro or holgado:
                ax.set_ylim(*r)
                cambios = True
        return cambios


def main():
    ap = argparse.ArgumentParser(description="Visualizador en tiempo real de la telemetría")
    ap.add_argument("archivo", nargs="?", help="CSV a seguir (por defecto, el registro_datos_*.csv más reciente)")
    ap.add_argument("--ventana", type=float, default=10.0, help="segundos visibles (default 10)")
    ap.add_argument("--fps", type=float, default=30.0, help="cuadros por segundo (default 30)")
    args = ap.parse_args()

    visor = Visor(LectorCSV(args.archivo, args.ventana), args.fps)
    plt.show()
    return visor


if __name__ == "__main__":
    main()
