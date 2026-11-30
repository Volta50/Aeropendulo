"""
Sintesis H-infinito (d_i / d_o) y exportacion de coeficientes al firmware v6.

Reproduce el diseño de Hinf_dido.m (MATLAB) con python-control y genera
mainSystem/hinfCoeffs.h con el controlador discretizado a Ts = 4 ms.

Planta generalizada (por cada juego de coeficientes):
    w = [d_o; d_i],  z = [W1*y_o; W2*u; W3*y],  medida e = -y_o
    y = G*(u + W_di*d_i),  y_o = y + W_do*d_o
    G = 1/(J s^2 + b s + k0)          k0 = mgl*cos(th0)   (th0 = 50°)
    (opcional) G = G / (tau_m s + 1)  retardo de 1er orden del motor

Implementacion en el firmware (plantController.cpp, HinfController):
    tau = mgl*sin(theta)  +  k0*e  +  K(z)*e
          gravedad         resorte    controlador H-inf
          (exacta)         virtual
Con la gravedad compensada la planta es 1/(J s^2 + b s) y el resorte virtual k0 la vuelve
1/(J s^2 + b s + k0): la misma planta del diseño, en CUALQUIER angulo (no solo en th0).

Reduccion y discretizacion:
  1. Modos de K con |p| > W_MAX (artefactos numericos de hinfsyn, p. ej. -1e9 o el par
     polo-cero en -2000) se residualizan: r/(s-p) -> -r/p (se suman a la ganancia directa).
  2. K = D + c_s/(s - p_s) + K_f(s): el modo mas lento (casi integrador) va aparte porque es
     el que necesita anti-windup; K_f es el resto (orden <= 4).
  3. Cada parte se discretiza por ZOH con Ts; K_f se lleva a forma modal real (bloques 2x2
     para polos complejos) para que los coeficientes en float queden bien condicionados.

Requiere python-control y slycot (no estan en pyproject.toml):
    uv run --with control --with slycot python hinf_coeficientes.py
    python hinf_coeficientes.py --no-escribir     -> solo muestra los coeficientes
"""
import argparse
import os

import numpy as np
import scipy.linalg as sla
import control as ct

# ----------------------------------------------------------------------------------------
# Parametros (iguales a Hinf_oldMan.m / Hinf_dido.m y al firmware)
# ----------------------------------------------------------------------------------------
J = 76.087e-6 + 13.282e-6 + 12e-3 * 6.8e-2**2 + 12e-3 * 159e-3**2   # 4.4823e-4 kg m^2
MGL = (12e-3 * 159e-3 - 12e-3 * 6.8e-2) * 9.81                        # 1.0713e-2 N m
B = 6.74e-4
TH0_DEG = 50.0
K0 = MGL * np.cos(np.radians(TH0_DEG))
TS = 0.004            # debe coincidir con TS_CONTROL_US en mainSystem.ino
W_MAX = 500.0         # [rad/s] modos mas rapidos se residualizan (Nyquist = 785 rad/s)
HINF_MAX_FAST = 4     # orden maximo de K_f admitido por el firmware

s = ct.tf("s")

# Juegos de coeficientes. tau_prefiltro: prefiltro de referencia "auto" para ese juego [s].
JUEGOS = [
    dict(nombre="dido", descripcion="Hinf_dido.m tal cual (sin retardo del motor)",
         M=2, A=1e-3, w_b=3.0, MT=1.5, AT=1e-2, w_bT=20.0, KS_max=0.05, di_max=0.01,
         tau_motor=0.0, tau_prefiltro=0.5),
    dict(nombre="retardo", descripcion="como dido + retardo de 50 ms del motor en la planta, w_b=2, w_bT=15",
         M=2, A=1e-3, w_b=2.0, MT=1.5, AT=1e-2, w_bT=15.0, KS_max=0.05, di_max=0.01,
         tau_motor=0.05, tau_prefiltro=0.5),
]


def planta(tau_motor):
    G = 1 / (J * s**2 + B * s + K0)
    return G / (tau_motor * s + 1) if tau_motor > 0 else G


def sintetizar(j):
    """Planta generalizada con d_o y d_i (igual que Hinf_dido.m) + hinfsyn."""
    G = planta(j["tau_motor"])
    W1 = (s / j["M"] + j["w_b"]) / (s + j["w_b"] * j["A"])
    W2 = ct.tf(1 / j["KS_max"], 1)
    W3 = (s + j["w_bT"] / j["MT"]) / (j["AT"] * s + j["w_bT"])
    W_di = ct.tf(j["di_max"], 1)
    W_do = ct.tf(1, 1)

    def blk(W, i, o, n):
        W = ct.ss(W)
        W.input_labels, W.output_labels, W.name = [i], [o], n
        return W

    Gs = blk(G, "up", "y", "G")
    P = ct.interconnect(
        [Gs, blk(W1, "yo", "z1", "W1"), blk(W2, "u", "z2", "W2"), blk(W3, "y", "z3", "W3"),
         blk(W_di, "d_i", "di_w", "Wdi"), blk(W_do, "d_o", "do_w", "Wdo"),
         ct.summing_junction(["u", "di_w"], "up", name="Si"),
         ct.summing_junction(["y", "do_w"], "yo", name="So"),
         ct.summing_junction(["-yo"], "e", name="Se")],
        inplist=["d_o", "d_i", "u"], outlist=["z1", "z2", "z3", "e"])
    K, _, gamma, _ = ct.hinfsyn(P, 1, 1)
    return ct.ss(K), gamma, G


def separar(K):
    """K -> (D, p_s, c_s, K_f): ganancia directa, modo lento y resto (continuo)."""
    A, Bk, C, D = (np.asarray(x) for x in (K.A, K.B, K.C, K.D))
    ev, V = np.linalg.eig(A)
    res = (C @ V).ravel() * (np.linalg.inv(V) @ Bk).ravel()
    rapido = np.abs(ev) >= W_MAX
    Dn = (D.item() + np.sum(res[rapido] / (-ev[rapido]))).real
    ev, res = ev[~rapido], res[~rapido]

    i = int(np.argmin(np.abs(ev)))
    if abs(ev[i].imag) > 1e-9:
        raise SystemExit("El modo mas lento es complejo: el firmware espera un modo lento real.")
    p_s, c_s = ev[i].real, res[i].real

    num, den = np.zeros(1, complex), np.ones(1, complex)
    for k, (p, r) in enumerate(zip(ev, res)):
        if k == i:
            continue
        num = np.polyadd(np.polymul(num, [1, -p]), r * den)
        den = np.polymul(den, [1, -p])
    K_f = ct.ss(ct.tf(np.real(num), np.real(den))) if len(den) > 1 else None
    return Dn, p_s, c_s, K_f


def discretizar(Dn, p_s, c_s, K_f):
    a_s = np.exp(p_s * TS)
    b_s = (a_s - 1) / p_s
    if K_f is None:
        return dict(D=Dn, aS=a_s, bS=b_s, cS=c_s, AF=np.zeros((0, 0)), BF=np.zeros(0), CF=np.zeros(0))
    Kd = ct.c2d(K_f, TS, "zoh")
    Ad, Bd, Cd, Dd = (np.asarray(x, float) for x in (Kd.A, Kd.B, Kd.C, Kd.D))
    # Forma modal real (bloques 2x2 para pares complejos)
    ev, V = np.linalg.eig(Ad)
    _, Vr = sla.cdf2rdf(ev, V)
    T = np.real(Vr)
    Ti = np.linalg.inv(T)
    AF, BF, CF = Ti @ Ad @ T, (Ti @ Bd).ravel(), (Cd @ T).ravel()
    AF[np.abs(AF) < 1e-12] = 0.0
    if AF.shape[0] > HINF_MAX_FAST:
        raise SystemExit(f"K_f de orden {AF.shape[0]} > HINF_MAX_FAST = {HINF_MAX_FAST}")
    return dict(D=Dn + Dd.item(), aS=a_s, bS=b_s, cS=c_s, AF=AF, BF=BF, CF=CF)


def reconstruir_continuo(Dn, p_s, c_s, K_f):
    Kr = ct.tf(Dn, 1) + ct.tf(c_s, [1, -p_s])
    return Kr + ct.ss2tf(K_f) if K_f is not None else Kr


def f(x):
    return f"{x:.9e}f"


def bloque_cpp(j, c):
    n = c["AF"].shape[0]
    AF = [[c["AF"][r, k] if (r < n and k < n) else 0.0 for k in range(HINF_MAX_FAST)] for r in range(HINF_MAX_FAST)]
    BF = [c["BF"][r] if r < n else 0.0 for r in range(HINF_MAX_FAST)]
    CF = [c["CF"][r] if r < n else 0.0 for r in range(HINF_MAX_FAST)]
    filas = ",\n".join("            {" + ", ".join(f(x) for x in fila) + "}" for fila in AF)
    return (
        f"    {{   // {j['descripcion']}\n"
        f"        \"{j['nombre']}\",\n"
        f"        {f(TS)},   // tsDiseno [s]\n"
        f"        {f(K0)},   // k0 resorte virtual [N m/rad]\n"
        f"        {f(c['D'])},   // D [N m/rad]\n"
        f"        {f(c['aS'])}, {f(c['bS'])}, {f(c['cS'])},   // aS, bS, cS (modo lento)\n"
        f"        {n},   // nF\n"
        f"        {{\n{filas}\n        }},\n"
        f"        {{{', '.join(f(x) for x in BF)}}},\n"
        f"        {{{', '.join(f(x) for x in CF)}}},\n"
        f"        {f(j['tau_prefiltro'])}   // tauPrefiltro auto [s]\n"
        f"    }}"
    )


def main():
    ap = argparse.ArgumentParser(description="Sintesis H-inf y exportacion a hinfCoeffs.h")
    ap.add_argument("--no-escribir", action="store_true", help="no escribir mainSystem/hinfCoeffs.h")
    args = ap.parse_args()

    G_lag = planta(0.05)
    bloques = []
    for j in JUEGOS:
        K, gamma, G = sintetizar(j)
        partes = separar(K)
        c = discretizar(*partes)
        Kr = reconstruir_continuo(*partes)
        _, pm, _, _, wc, _ = ct.stability_margins(G * Kr)
        _, pm_lag, _, _, wc_lag, _ = ct.stability_margins(G_lag * Kr)
        zeta = min(-p.real / abs(p) for p in ct.poles(ct.feedback(G * Kr, 1)))
        print(f"\n[{j['nombre']}] {j['descripcion']}")
        print(f"  gamma = {gamma:.3f}   zeta_min (planta de diseño) = {zeta:.2f}")
        print(f"  PM planta de diseño = {pm:.1f}° @ {wc:.2f} rad/s   PM con retardo 50 ms = {pm_lag:.1f}° @ {wc_lag:.2f} rad/s")
        print(f"  K(s) = {partes[0]:.5f} + {partes[2]:.5f}/(s + {-partes[1]:.4f})"
              + (f" + K_f(s), polos K_f = {np.round(ct.poles(partes[3]), 3)}" if partes[3] is not None else ""))
        print(f"  discreto: D={c['D']:.6f} aS={c['aS']:.8f} bS={c['bS']:.6e} cS={c['cS']:.6f} nF={c['AF'].shape[0]}")
        bloques.append(bloque_cpp(j, c))

    cabecera = f"""#ifndef HINFCOEFFS_H
#define HINFCOEFFS_H

// ===========================================================================
// ARCHIVO GENERADO por python/analisis/hinf_coeficientes.py -- no editar a mano.
// Controlador H-infinito (d_i / d_o, ver Hinf_dido.m) discretizado por ZOH.
//
//   e  = ref - theta                [rad]
//   uK = D*e + cS*xs + CF . xf      [N m]
//   xs <- aS*xs + bS*e              (modo lento, casi integrador: lleva anti-windup)
//   xf <- AF*xf + BF*e              (resto de K, forma modal real)
//   tau = mgl*sin(theta) + k0*e + uK
//
// Los coeficientes solo valen para el Ts con el que se discretizaron (tsDiseno).
// ===========================================================================

#define HINF_MAX_FAST {HINF_MAX_FAST}

struct HinfCoeffs {{
    const char* nombre;
    float tsDiseno;                          // [s]
    float k0;                                // resorte virtual mgl*cos(th0) [N m/rad]
    float D;                                 // ganancia directa [N m/rad]
    float aS, bS, cS;                        // modo lento
    int nF;                                  // orden de la parte rapida (<= HINF_MAX_FAST)
    float AF[HINF_MAX_FAST][HINF_MAX_FAST];
    float BF[HINF_MAX_FAST];
    float CF[HINF_MAX_FAST];
    float tauPrefiltro;                      // prefiltro de referencia en modo auto [s]
}};

static const HinfCoeffs HINF_JUEGOS[] = {{
{(",\n").join(bloques)}
}};

static const int HINF_NUM_JUEGOS = sizeof(HINF_JUEGOS) / sizeof(HINF_JUEGOS[0]);

#endif
"""
    if args.no_escribir:
        print("\n" + cabecera)
        return
    ruta = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                                         "mainSystem", "hinfCoeffs.h"))
    with open(ruta, "w") as fh:
        fh.write(cabecera)
    print(f"\nEscrito {ruta}")


if __name__ == "__main__":
    main()
