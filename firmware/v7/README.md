# Aeropéndulo — firmware v7

v7 = v6 + **controlador LQR seleccionable** (`C3`, ganancias con `L<k1>,<k2>`). Con `C0` (por defecto) el
firmware se comporta igual que v6. Ver [Controlador LQR](#controlador-lqr) y [Cambios respecto a v6](#cambios-respecto-a-v6).

```
v7/
├── mainSystem/              Sketch de Arduino (ESP32). Abrir mainSystem.ino
│   ├── mainSystem.ino       Pines, Ts del lazo, ganancias iniciales del PID y del LQR, controlador inicial
│   ├── hinfCoeffs.h         Coeficientes del H∞ discretizado (GENERADO por hinf_coeficientes.py)
│   ├── loopTimer.h          Planificador de periodo fijo (Ts) con estadísticas
│   ├── systemConfig.*       Serial, MCPWM (puente H TB6612), I2C, SD
│   ├── plantStatus.*        Sensores (AS5600 + MPU6050), motor y perfiles (rampas)
│   ├── plantController.*    PID, H∞ o LQR en torque + compensación de gravedad, secuencias F
│   └── syncMenu.*           Comandos por serial y paquete binario de telemetría
├── python/
│   ├── communicate.py       Captura + consola de comandos (detecta el puerto)
│   ├── visualizador.py      Tiempo real: ángulo, torque (comandado/aplicado/gravedad), PWM, gyro
│   ├── visualizar_experimento.py   Gráfica de un CSV de experimento (rampa, secuencia)
│   └── analisis/
│       ├── curva_torque_rampa.py   Curva V→τ del motor desde una rampa R (+ TORQUE_SAT)
│       ├── simular_pid.py          Simulador del lazo con PID (probar ganancias antes de flashear)
│       ├── simular_hinf.py         Simulador del lazo con H∞ (lee hinfCoeffs.h) vs PID
│       ├── hinf_coeficientes.py    Síntesis H∞ (d_i/d_o) → hinfCoeffs.h (requiere control + slycot)
│       ├── friccion_viscosa.py     Decremento logarítmico de la respuesta libre
│       └── Pendientes_V2T.py       Ajuste V→τ antiguo (LUT de v4)
└── telemetria/
    ├── registros/           registro_datos_<fecha>.csv  (todo lo recibido)
    ├── experimentos/        <rampa|secuencia|...>_<nn>_<fecha>.csv  (uno por ensayo)
    ├── ensayos/             Datos de referencia para los scripts de análisis
    └── graficas/            Figuras generadas por los scripts de análisis
```

Los datos de v4 se quedan en `v4/mainSystem/` y los de v5 en `v5/telemetria/` (no se duplicaron). En v6 solo
se copió `ensayos/respuesta_libre_amortiguada.csv` (lo usa `friccion_viscosa.py`). Para `curva_torque_rampa.py`
pasa la ruta de la rampa de v5: `python curva_torque_rampa.py ../../../v5/telemetria/experimentos/rampa_02_2026-11-29_22-28-25.csv`.

## Compilar el firmware

Requiere **esp32 by Espressif 3.3.12** (Arduino IDE → Boards Manager). Usar la misma versión en todas
las máquinas desde las que se flashea.

> **No usar 3.3.8:** el firmware compila y arranca, pero la telemetría se congela ~0.4 s después de que
> el motor arranca (primer `P` o `A`/`H`), en Windows y en Linux. Reflasheado con 3.3.12 funciona bien.

Librerías usadas: Adafruit MPU6050 2.2.9, Adafruit BusIO 1.17.4, Adafruit Unified Sensor 1.1.15.

## Uso

```bash
uv sync                          # desde la raíz del repo (instala pyserial, numpy, pandas, matplotlib, scipy)
cd firmware/v7/python
uv run communicate.py            # o: python communicate.py
python communicate.py            # detecta los puertos; si hay un único ESP32 lo usa directo
python communicate.py COM11      # forzar un puerto
python communicate.py --listar   # solo listar puertos
python visualizador.py           # en otra terminal  (opciones: --ventana 10 --fps 30)
```

Para detectar el ESP32, `communicate.py` busca el VID USB de los conversores típicos (CP210x, CH340/CH9102,
FTDI, Espressif nativo). Si hay varios puertos, aparece un menú numerado (Enter = el primero, `r` = refrescar).
Los mensajes de texto del ESP32 (arranque, ganancias, errores) se muestran como `[ESP32] ...`.

Requiere **pyserial**. El paquete `serial` de PyPI es otro y rompe el script (ya corregido en `pyproject.toml`).

## Lazo de control a periodo fijo

`TS_CONTROL_US = 4000` en `mainSystem.ino` (250 Hz). En cada tick, en este orden:

1. se leen los sensores (AS5600 + MPU6050)
2. corre el PID con `dt = Ts` constante
3. se envía un paquete de telemetría con el `micros()` del tick

Así cada fila del CSV es exactamente la muestra que usó el controlador y el PWM que aplicó, y la
telemetría queda a la misma tasa que el control (`TELEMETRIA_CADA_N_TICKS` para diezmar). Los ticks no
acumulan deriva (siguiente = anterior + Ts); si una iteración tarda más de un periodo se cuenta un overrun.

Se eligió 4 ms porque el PID de v4 corría en la práctica a ~3.3 ms (con eso se sintonizó) y deja margen para
el I2C. **Antes de bajarlo, manda `I`**: muestra el tiempo de ejecución máximo, el jitter y los overruns
desde el último `I`. Si `exec max` queda bien por debajo de 2 ms, se puede probar `TS_CONTROL_US = 2000`
(500 Hz).

El filtro del gyro del término derivativo ahora se define por su constante de tiempo (`TAU_GYRO_S = 1.35 ms`,
equivalente al `alpha = 0.71` de v4 a ~3.3 ms), así que no cambia si se cambia Ts.

## Telemetría

Paquete binario de 52 bytes por tick (`SensorDataPacket` en `syncMenu.h` ↔ `FORMATO_PAQUETE` en
`communicate.py`). Columnas del CSV:

`Timestamp_us, PWM_Porcentaje, Angulo_Grados, Acc_X..Z, Gyr_X..Z, Referencia, Tau_cmd, Tau_aplicado, Estado`

- `Tau_cmd` [N·m]: torque que pide la ley de control (PID o H∞, + gravedad) **antes** de saturar. NaN sin control activo.
- `Tau_aplicado` [N·m]: torque que da el modelo del motor con el PWM **realmente aplicado** (ya saturado y
  con zona muerta). También se llena en rampas y en modo manual.

`visualizador.py` dibuja ambos junto a mgl·sinθ y las líneas ±TORQUE_SAT, así se ve cuándo satura el
actuador. Usa eje de tiempo relativo y *blitting*: ~16 ms por cuadro frente a ~85 ms redibujando la figura
completa. Lee también los CSV antiguos (sin columnas de torque).

## Comandos

| Comando | Acción |
|---|---|
| `P<ang>[,<pwm>]` | Control (PID o H∞ según `C`) a `ang` grados (−55 a 180) con PWM máximo `pwm`% (Ej: `P90,50`) |
| `C[n]` | Controlador: `C` lista, `C0` PID, `C1` H∞ `dido`, `C2` H∞ `retardo`, `C3` LQR. Se puede cambiar con el lazo activo |
| `L<k1>,<k2>` | Ganancias del LQR en N·m/rad y N·m·s/rad (Ej: `L0.02865,0.005017`) |
| `K<kp>,<ki>,<kd>` | Cambiar las ganancias del PID (Ej: `K60,45,40`) |
| `G` | Ver el controlador activo, las ganancias y el prefiltro |
| `W[tau]` | Prefiltro de referencia: `W` auto (PID: Kp/Ki, H∞ y LQR: 0.5 s), `W0` apagado, `W1.5` manual en segundos |
| `I` | Tiempos del lazo: Ts, ejecución último/máx, jitter, overruns (y los reinicia) |
| `F<a1>,...,<an>,<t_ms>` | Secuencia de referencias, `t_ms` por cada una (máx. 20) |
| `R` / `D` / `T` `<paso>,<t_ms>[,<max>]` | Rampa ascendente / descendente / sube y baja |
| `H<pwm>` / `A<pwm>` | Manual horario / antihorario |
| `S` / `E` | Stop suave (coast) / Paro de emergencia (freno) |
| `Z` | Recalibrar ceros con el sistema en reposo |

## Controlador LQR

Diseño en `lqr_aero.m` (MATLAB Drive, carpeta Aeropendulum). Con la gravedad compensada la planta es

```
J θ'' + b θ' = v        A = [0 1; 0 −b/J],  B = [0; 1/J],  x = [θ − ref; θ']
K = lqr(A, B, Q, R)     Q = diag(1/(10°)², 1/(2 rad/s)²),  R = 1/(0.005 N·m)²
```

Ley en el firmware (`plantController::LQRcontroller`):

```
tau = mgl·sin θ  +  K1·e  −  K2·θ'          e = ref_filtrada − θ  [rad],  θ' = gyro filtrado [rad/s]
```

- Ganancias por defecto (`LQR_K1_INICIAL`, `LQR_K2_INICIAL` en `mainSystem.ino`): **K1 = 0.02865 N·m/rad,
  K2 = 0.005017 N·m·s/rad**. Polos de lazo cerrado en −6.3 ± 4.9j rad/s. En unidades del PID equivale a
  un PD con Kp = K1/J = 64 y Kd = K2/J = 11.2.
- Si cambias `Q` o `R` en `lqr_aero.m`, copia la nueva `K` con `L<K(1)>,<K(2)>` (en caliente) o en
  `mainSystem.ino` (permanente). Diseño continuo: a Ts = 4 ms la diferencia con `dlqr` es despreciable.
- **Sin integrador**: la fricción de Coulomb y el error en mgl dejan un error pequeño en estado estacionario.
- Prefiltro automático de 0.5 s (`W` para cambiarlo): evita que un escalón grande sature el motor.
- Cambio de controlador con el lazo activo: el LQR no tiene estado, así que al pasar a `C3` el torque salta a
  `K1·e − K2·θ'`. Al salir de `C3` hacia el PID o el H∞, ese cambio sí es sin salto (igual que en v6).

Primera prueba sugerida: `C3`, `P50,70`, luego `F40,60,50,30,50,3000`. Compara con `C0` en la misma secuencia.

## Cambios respecto a v6

- Controlador LQR (`C3`) y comando `L<k1>,<k2>`. `G` y `C` lo muestran.
- `CTRL_TIPO_LQR = HINF_NUM_JUEGOS + 1`: si se agregan juegos H∞ en `hinfCoeffs.h`, el número del LQR se corre.
- Python: menú de `communicate.py` con `C3` y `L`.
- Telemetría: **sin cambios** (mismo paquete de 52 bytes).
- **Mediana de 3 en el gyro** (antes del filtro EMA). El MPU6050 da lecturas falsas de una sola muestra
  (p. ej. −4.5 rad/s entre dos de −0.5; 228 saltos > 1 rad/s en `registro_datos_2026-12-02_12-56-45.csv`,
  también aparecen en v6). Con `K2` del LQR cada pico pedía torque negativo y **el motor se invertía un tick al
  55–70 % de PWM**. La mediana los elimina con 1 tick de retardo como máximo. Afecta también al PID (Kd).
- **Sin reversa por defecto** (`PERMITIR_REVERSA = false` en `mainSystem.ino`): el torque pedido se limita a
  ≥ 0, como en el modelo de MATLAB (`tau_min = 0`). Ese límite cuenta como saturación inferior para el
  anti-windup del PID y del H∞ (no integran hacia abajo mientras el motor está en 0). Para bajar, el péndulo cae
  por gravedad; cerca de 180° no hay con qué frenar si se pasa. Con `true` vuelve el comportamiento de v6.
  `C` muestra si la reversa está permitida.

## Controlador H∞

### Qué es

El controlador de `Hinf_dido.m` (MATLAB): síntesis H∞ con planta generalizada `w = [d_o; d_i]`,
`z = [W1·y_o; W2·u; W3·y]`. La perturbación de entrada `d_i` evita que el controlador cancele los polos poco
amortiguados de la planta, que es lo que hacía oscilar al diseño con `mixsyn` (desarrollo en `Hinf_cancelacion.md`,
junto a `Hinf_dido.m` en MATLAB Drive).

Pesos (iguales a `Hinf_dido.m`): `W1 = (s/2 + 3)/(s + 3e-3)`, `W2 = 1/0.05`, `W3 = (s + 20/1.5)/(0.01 s + 20)`,
`W_di = 0.01 N·m`, `W_do = 1`. Planta de diseño `G = 1/(J s² + b s + k0)` con `k0 = mgl·cos 50°`.

### Implementación

```
tau = mgl·sin θ  +  k0·e  +  K(z)·e          e = ref_filtrada − θ   [rad]
      gravedad      resorte    H∞
      (como el PID) virtual
```

Con la gravedad compensada la planta queda `1/(J s² + b s)`. El resorte virtual `k0·e` la vuelve
`1/(J s² + b s + k0)`, que es exactamente la planta con la que se diseñó K. Así **el lazo lineal es el del
diseño en cualquier ángulo**, no solo en 50° (el `.slx` usaba un feedforward constante `mgl·sin 50°`, que solo
vale cerca de 50°).

K(z) se implementa como (ver `hinfCoeffs.h`):

```
uK = D·e + cS·xs + CF·xf
xs ← aS·xs + bS·e      modo lento (polo en −0.003 rad/s, casi integrador)
xf ← AF·xf + BF·e      resto de K, forma modal real
```

- Los modos que `hinfsyn` deja a −1e9 rad/s y el par polo-cero en −2000 rad/s se residualizan (se suman a D).
  El K que queda es de orden 2 (`dido`) o 3 (`retardo`).
- Se discretiza por ZOH con Ts = 4 ms. `hinfCoeffs.h` guarda el Ts usado y el firmware se niega a usar el H∞ si
  `TS_CONTROL_US` es otro (regenerar con `hinf_coeficientes.py`).
- **Anti-windup**: el modo lento no avanza mientras la salida satura en la dirección del error (igual que la
  integral del PID) y se limita a 2.5× el torque disponible.
- **Prefiltro de referencia**: el H∞ es de 1 grado de libertad y `|T|` tiene un pico de 1.11: sin prefiltro el
  sobrepico simulado es de 20–45 %. En modo auto (`W`) el H∞ usa un prefiltro de 0.5 s.
- **Cambio sin salto** (`C` con el lazo activo): el nuevo controlador arranca entregando el mismo torque que el
  anterior en el último ciclo (se carga en la integral del PID o en el modo lento del H∞).
- La medida es solo el ángulo del AS5600 (el H∞ no usa el gyro). Ruido de cuantización: 0.088° × |K(∞)| ≈
  0.08 mN·m (~0.4 % de PWM).

### Juegos de coeficientes

| `C` | Juego | Planta de diseño | γ | MF en el diseño | MF con 50 ms de retardo del motor |
|---|---|---|---|---|---|
| `C1` | `dido` | `Hinf_dido.m` tal cual | 1.22 | 57.8° @ 7.6 rad/s | 38.4° |
| `C2` | `retardo` | igual + `1/(0.05 s + 1)` del motor, `w_b = 2`, `w_bT = 15` | 1.29 | 56.9° | 56.9° @ 6.6 rad/s |

Para cambiar pesos o agregar juegos: editar `JUEGOS` en `python/analisis/hinf_coeficientes.py` y correr

```bash
cd firmware/v7/python/analisis
uv run --with control --with slycot python hinf_coeficientes.py    # reescribe mainSystem/hinfCoeffs.h
```

### Simulación (`simular_hinf.py`, misma planta que `simular_pid.py`)

Retardo del motor 50 ms, fricción de Coulomb 0.3 mN·m, prefiltro auto. Sobrepico / asentamiento 2 %:

| Escalón | H∞ `dido` (C1) | H∞ `retardo` (C2) | PID 27/27/7.5 (C0) |
|---|---|---|---|
| 0→10° | 0 % / 2.0 s | 0 % / 1.4 s | 0.5 % / 2.4 s |
| 20→40° | 0 % / 2.1 s | 0 % / 1.1 s | 0.4 % / 2.3 s |
| 50→80° | 0.2 % / 3.5 s | 2.0 % / 2.0 s | 0 % / 2.3 s |
| 120→130° | **39 %** / 5.7 s | **29 %** / 1.7 s | 0 % / 2.6 s |
| 90→180° | 0.9 % / 2.2 s | 4.1 % / 2.3 s | 0 % / 2.8 s |

El H∞ llega al 90 % en 0.5–1 s (el PID en ~1.7 s). Limitaciones que muestra la simulación:

- **Escalones chicos por encima de ~90°** (100→110 … 140→150): sobrepico de 30–40 % con `dido`. No es saturación
  (el torque no pasa de 15 mN·m). La compensación de gravedad pasa por el retardo del motor; por encima de 90° la
  rigidez gravitatoria `mgl·cos θ` es negativa y el resto sin compensar desestabiliza. El H∞ tiene más ancho de
  banda que el PID (cruce en ~7 rad/s frente a ~3) y lo nota más. `C2` lo reduce pero no lo elimina.
- **Retardo del motor de 100 ms**: 120→130° pasa a 160–200 % y 90→180° no asienta en 10 s. El PID aguanta.
- **Sin prefiltro** (`W0`): sobrepico de 20–45 % en todos los escalones.

Primeras pruebas sugeridas en la planta real: cerca del punto de diseño y con PWM limitado, p. ej.
`C2`, `P50,70`, luego `F40,60,50,30,50,3000`. Comparar con `C0` en la misma secuencia.

## Historial: cambios de v6 respecto a v5

- **Controlador H∞ seleccionable** (`C0` PID, `C1`/`C2` H∞) con cambio sin salto, coeficientes en `hinfCoeffs.h`.
  `CONTROLADOR_INICIAL` en `mainSystem.ino` (0 = PID, como v5).
- `plantController`: el corte de seguridad, el prefiltro, el filtro del gyro y la conversión torque→PWM se
  sacaron a `update()` / `applyTorque()` y los comparten PID y H∞. La ley PID no cambió.
  El filtro del gyro corre siempre (también con H∞) para que el cambio a PID sea sin salto.
- El mensaje del corte de seguridad dice "control detenido" en vez de "PID detenido".
- `G` muestra el controlador activo; `C` lista los disponibles.
- Python: `simular_hinf.py` y `hinf_coeficientes.py`; menú de `communicate.py` con `C`.
- Telemetría: **sin cambios** (mismo paquete de 52 bytes). El controlador activo no va en el paquete; queda en la
  salida de texto (`[ESP32] Controlador ...`) que `communicate.py` muestra al mandar `C` o `G`.

## Historial: cambios de v5 respecto a v4

**Control**
- Un solo set de ganancias, las que v4 usaba a 90°: **Kp = 60, Ki = 45, Kd = 40** (`mainSystem.ino`).
  Se eliminó la tabla de gain scheduling, `setTablePID` y `setGlobalPID`. `K` ahora recibe 3 valores.
- Se quitó la compensación viscosa (en v4 ya estaba anulada con `0*_b`) y el parámetro `_b`.
- El estado del filtro del gyro pasó de `static` local a miembro de la clase y se reinicia en cada
  `P`/`F` (antes arrastraba el valor del ensayo anterior).

**Errores corregidos**
- **PID a periodo fijo** (ver sección anterior). En v4 corría en cada iteración del loop con `dt` medido,
  así que su tasa dependía del tiempo de las lecturas I2C y la telemetría iba por otro reloj.
- **MPU6050 leído 3 veces por ciclo**: llamar `getEvent()` en los sub-sensores de temp, accel y gyro repite la
  lectura I2C completa (14 bytes) cada vez. Ahora es una sola `mpu.getEvent(&a, &g, &t)`. El loop es más
  rápido; en los CSV de v4 las muestras llegaban cada ~3.3 ms (~300 Hz) aunque se pedían 500 Hz.
- **Cuelgue si el MPU6050 no responde**: los punteros `mpu_temp/accel/gyro` quedaban sin inicializar y se
  usaban en cada ciclo. Ahora se comprueba `mpuOK()`.
- **Paro de emergencia `E`**: no ponía `currentDuty` a 0 y la telemetría seguía mostrando el último PWM.
- **Calibración del ángulo**: promedio aritmético del valor crudo; si el reposo caía cerca del cruce
  0/4095 el cero quedaba en ~180°. Ahora es un promedio circular.
- `Serial.println` en el constructor del controlador (objeto global) se ejecutaba antes de `Serial.begin`.
- La dirección I2C del MPU que se pasaba a `SystemConfig` se ignoraba; ahora se usa en `mpu.begin()`.
- El buffer de comandos serie crecía sin límite si nunca llegaba fin de línea (ahora máx. 200 caracteres).

**Python**
- Lector de tramas con buffer: ya no pierde un byte al resincronizar y separa el texto del ESP32.
- Los CSV se guardan en `telemetria/`; los scripts de análisis leen y escriben ahí.
- `friccion_viscosa.py` usa `mgl = 0.0107` (el 0.0267 era un error previo). Solo afecta la ωn teórica
  que imprime; `c` se calcula con la ω medida.
- `pyproject.toml`: `serial` → `pyserial`, se agregaron `numpy`, `pandas`, `matplotlib`, y se quitó
  `readme = "README.md"` (el archivo no existe y hacía fallar `uv sync`).

## Modelo del motor (tensión → torque)

Identificado con `R5,10000,65` (`telemetria/experimentos/rampa_02_2026-11-29_22-28-25.csv`) usando el
equilibrio estático de cada escalón, τ = mgl·sin(θ_ss), con `python/analisis/curva_torque_rampa.py`:

| Modelo | RMSE [mN·m] | τ(100 %) [mN·m] | Nota |
|---|---|---|---|
| **lineal con zona muerta** k·(V−V0) | 0.19 | **17.3** | elegido: 2 parámetros, inversa exacta |
| potencia a·(V−V0)^n | 0.17 | 18.1 | n = 1.10, prácticamente lineal |
| poly2 b·(V−V0)+c·(V−V0)² | 0.16 | 18.9 | c casi nulo |
| cuadrático a·(V−V0)² | 0.41 | 23.9 | descartado (V0 < 0) |

Firmware (`plantController.cpp`):

```
K_TORQUE   = 0.00375 N·m/V
V_DZ       = 0.699 V    (13.2 % PWM)
TORQUE_SAT = K_TORQUE·(5.3 − V_DZ) = 0.01726 N·m   (extrapolado desde 65 %)
Torque2Voltage:  V = V_DZ + |τ|/K_TORQUE   (rampa suave de 0 a V_DZ para |τ| < 0.2 mN·m)
Voltage2Torque:  inversa exacta, saturada en TORQUE_SAT
```

**Cambio importante respecto al modelo anterior**: para sostener 90° (τ = mgl = 10.7 mN·m) el modelo viejo
pedía 41 % PWM; el ensayo muestra que hacen falta ~67 %. La compensación de gravedad ahora es correcta y
la integral ya no tiene que aportar ese ~25 % de PWM. Además la pendiente es 1/0.00375 frente a 1/0.0049:
la ganancia efectiva del PID sube ~31 % y el límite del anti-windup pasa de ~1.05 a ~2.1 rad. Con el modelo
correcto las ganancias se volvieron a diseñar (ver *Sintonía del PID*).

Límites del ensayo:
- Por encima de ~67 % PWM el péndulo pasaría de 90° y mgl·sinθ ya no puede medir el torque: el tramo
  65–100 % es extrapolación (rango entre modelos: 15.4–18.9 mN·m, según se ajuste hasta 55 % o hasta 65 %).
- Rampa solo ascendente: la fricción estática del pivote (se ve el stick-slip en `visualizar_experimento.py`)
  hace que el torque medido quede por debajo del real. Una rampa `T5,10000,65` (sube y baja) permite promediar
  ambos sentidos y quitar ese sesgo.
- Solo se midió un sentido de giro; el firmware asume el mismo modelo en reversa.
- Para validar TORQUE_SAT sin extrapolar: desde el reposo, `A100` (o el sentido que empuja hacia θ > 0) y
  medir la aceleración inicial: a θ ≈ 0, τ = J·θ̈ (derivada de Gyr_Z en los primeros ms).

## Sintonía del PID

Con `K60,45,40` el ensayo `registro_datos_2026-11-29_22-54-00.csv` (en el repo solo el tramo 120–245 s:
`registros/registro_datos_2026-11-29_22-54-00_recorte_120-245s.csv`) mostró un sobrepico de 25–40 % en todos
los escalones y un asentamiento de 7–8 s. Con la gravedad compensada, el lazo queda

```
θ'' = Kp·e + Ki·∫e − Kd·θ' − (b/J)·θ'   →   s³ + (Kd + b/J)·s² + Kp·s + Ki = 0,   lazo cerrado (Kp·s + Ki)/(…)
```

Con 60/45/40 los polos son −40 (Kd domina) y un par lento en −0.74 ± 0.76j, y el cero del PI en
−Ki/Kp = −0.75 cae justo encima de ese par: **ese cero es el que produce el sobrepico**. Bajar Ki o retocar
ganancias no lo quita.

Cambios:
1. **Prefiltro de referencia de 1er orden con τ = Kp/Ki** (automático, comando `W`). Cancela el cero del PI.
   Parte del ángulo actual al arrancar y continúa sin saltos al cambiar la referencia (P o F con el PID activo).
2. **Ganancias por ubicación de polos**, polo triple en −p: Kp = 3p², Ki = p³, Kd = 3p − b/J.
   Por defecto p = 3 → **Kp = 27, Ki = 27, Kd = 7.5**.
3. **Anti-windup condicional**: no integra mientras la salida está saturada en la dirección del error.
4. **Ya no se borra la integral al cambiar de referencia** con el PID activo; solo al arrancar desde reposo.

Simulación (`python/analisis/simular_pid.py`, con 50 ms de retardo del motor y 0.3 mN·m de fricción):

| Ganancias | Prefiltro | Sobrepico | Asentamiento 2 % |
|---|---|---|---|
| 60, 45, 40 | no | 20–26 % | ~5 s (real: 25–40 %, 7–8 s) |
| 60, 45, 40 | 1.33 s | ~5 % | 6.5–9 s |
| **27, 27, 7.5** | **1.0 s** | **0–1.6 %** | **~2.3 s** |
| 48, 64, 10.5 (p = 4) | 0.75 s | < 1 % | ~1.8 s |

Con 100 ms de retardo, en 120→130° el sobrepico de 27/27/7.5 sube a 5.5 % (0.55°). Si en la planta real
27/27/7.5 queda bien, se puede probar `K48,64,10.5` para ir más rápido. Para volver a lo anterior: `K60,45,40`.

## Rango de trabajo y corte de seguridad

El ángulo del AS5600 (0–360°) se pasa a un **rango continuo −90°…270°** (firmware y scripts de Python), así
180° (péndulo invertido) queda en medio del rango y no en el salto −180/+180.

- Referencias admitidas: **−55°…180°** (`REF_MIN`, `REF_MAX`).
- Corte de seguridad: fuera de **−60°…195°** (`ANGULO_CORTE_NEG`, `ANGULO_CORTE_POS`) el PID apaga el motor,
  **se detiene** y avisa por serie (`[ESP32] CORTE DE SEGURIDAD ...`). Hay que mandar otro `P`/`F`. Antes se
  reanudaba solo al salir de la zona, y eso producía la oscilación vista al pedir 140° con el corte en 135°.

**Cerca de 180° la planta es inestable en lazo abierto**: la gravedad empuja a alejarse del equilibrio con
mgl/J ≈ 24 rad/s². Kp = 27 > 24, así que el punto invertido se mantiene estable en lazo cerrado aunque la
compensación de gravedad fallara del todo, pero con poco margen; con 48/64/10.5 el margen es mayor.
Simulado (`simular_pid.py --pasos 130:180 90:180 ...`): sin sobrepico y asentamiento de 2–3.4 s, incluso con
mgl ±10 %, 100 ms de retardo del motor o empuje en reversa al 50 %.

En 180° el torque pedido ronda 0 y el motor cambia de sentido continuamente: es justo donde más importan la
zona muerta (V_DZ) y el empuje en reversa, que el modelo supone simétrico y no se midió. Es esperable un
pequeño ciclo límite ahí.

## Pendientes detectados (no modificados)

1. El corte de seguridad solo actúa con el PID activo; los comandos `H`/`A` y las rampas no tienen protección.
2. `driver/mcpwm.h` es el driver legado (deprecado en el core ESP32 3.x). Funciona, pero conviene migrar.
3. La SD se inicializa pero no se usa.
4. El lazo usa sondeo de `micros()`, no una interrupción: el jitter del tick es como mucho lo que tarde la
   iteración en curso (comandos serie / rampas), visible con `I`. El cálculo usa `dt = Ts` exacto.
