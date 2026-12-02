#include <Arduino.h>
#include "systemConfig.h"
#include "plantStatus.h"
#include "plantController.h"
#include "syncMenu.h"
#include "loopTimer.h"

// ============================================================
// TIEMPOS
// ============================================================
// Periodo FIJO del lazo de control. En cada tick, en este orden:
//   1) se leen los sensores   2) corre el PID con dt = Ts   3) se envia la telemetria
// Asi cada fila del CSV es exactamente la muestra que uso el controlador y el PWM que aplico.
// 4 ms (250 Hz) queda cerca de los ~3.3 ms a los que corria el PID en v4 (con lo que se
// sintonizo) y deja margen para las lecturas I2C. Usa el comando I para ver el tiempo de
// ejecucion real antes de bajarlo.
const uint32_t TS_CONTROL_US = 4000;

// Telemetria: 1 paquete cada N ticks (1 -> 250 Hz con Ts = 4 ms)
const uint32_t TELEMETRIA_CADA_N_TICKS = 1;

// Ts de los perfiles de motor (rampas en lazo abierto)
const uint32_t TS_PERFILES_MS = 10;

// ============================================================
// GANANCIAS DEL PID
// ============================================================
// Con gravedad compensada el lazo queda  theta'' = Kp*e + Ki*int(e) - Kd*theta' - (b/J)*theta'
// -> polinomio caracteristico  s^3 + (Kd + b/J) s^2 + Kp s + Ki.
// Ubicacion de polos: polo triple en s = -p  ->  Kp = 3p^2, Ki = p^3, Kd = 3p - b/J  (b/J = 1.5)
//   p = 3 -> 27, 27, 7.5   (simulado: asentamiento ~2.3 s, sobrepico < 2 % con prefiltro)
//   p = 4 -> 48, 64, 10.5  (mas rapido, ~1.8 s)
// Antes (v4/v5 inicial): 60, 45, 40 -> polos lentos en -0.74 +- 0.76j, sobrepico 25-40 %.
// Se cambian en caliente con K<kp>,<ki>,<kd>. El prefiltro de referencia (tau = Kp/Ki,
// comando W) es lo que elimina el sobrepico: cancela el cero del PI en s = -Ki/Kp.
const float KP_INICIAL = 27.0f;
const float KI_INICIAL = 27.0f;
const float KD_INICIAL = 7.5f;

// ============================================================
// GANANCIAS DEL LQR
// ============================================================
// K = lqr(A, B, Q, R) de lqr_aero.m (MATLAB Drive), con la gravedad compensada:
//   A = [0 1; 0 -b/J], B = [0; 1/J], Q = diag(1/(10°)^2, 1/(2 rad/s)^2), R = 1/(0.005 N m)^2
//   -> polos en -6.3 +- 4.9j rad/s  (equivale a un PD con Kp = K1/J = 64, Kd = K2/J = 11.2)
// Ley: tau = mgl*sin(theta) + K1*(ref - theta) - K2*theta_dot. Se cambian en caliente con L<k1>,<k2>.
const float LQR_K1_INICIAL = 0.02865f;    // [N m / rad]
const float LQR_K2_INICIAL = 0.005017f;   // [N m s / rad]

// ============================================================
// REVERSA DEL MOTOR
// ============================================================
// false: el torque pedido se limita a >= 0 (la helice solo empuja hacia angulos positivos; para bajar
//        se deja caer por gravedad). Es lo que supone el modelo de MATLAB (tau_min = 0).
//        Consecuencia: por encima de ~150-180° no hay con que frenar si se pasa; no pedir 180°.
// true : comportamiento de v6 (el motor invierte el giro cuando la ley pide torque negativo).
const bool PERMITIR_REVERSA = false;

// ============================================================
// CONTROLADOR INICIAL
// ============================================================
// 0 = PID (por defecto, mismo comportamiento que v5)
// 1 = H-inf 'dido'    : Hinf_dido.m tal cual (planta sin retardo del motor)
// 2 = H-inf 'retardo' : mismo diseño con el retardo de 50 ms del motor en la planta
// 3 = LQR             : ganancias LQR_K1_INICIAL / LQR_K2_INICIAL (CTRL_TIPO_LQR)
// Los juegos H-inf estan en hinfCoeffs.h (generado por python/analisis/hinf_coeficientes.py,
// discretizado para TS_CONTROL_US = 4000). Se cambia en caliente con C<n>.
const int CONTROLADOR_INICIAL = 0;

// ============================================================
// PINES
// ============================================================
byte motorPins[] = {25, 26, 27};      // PWMA, AIN1, AIN2 (TB6612)
byte stbyPin = 33;
byte i2cPins[] = {21, 22};            // SDA, SCL
byte spiPins[] = {23, 19, 18, 5};     // MOSI, MISO, SCK, CS
byte mpuI2CAddress = 0x68;

SystemConfig sistema(spiPins, i2cPins, motorPins, stbyPin, mpuI2CAddress);
plantStatus planta(&sistema);
plantController controlador(&planta);
LoopTimer lazo(TS_CONTROL_US);
SyncMenu menu(&planta, &controlador, &lazo);

void setup() {
  sistema.start();
  planta.calibrateSensors();

  planta.setSamplingTime(TS_PERFILES_MS);
  controlador.setSamplingTime(lazo.periodSec());
  controlador.setPID(KP_INICIAL, KI_INICIAL, KD_INICIAL);
  controlador.setLQR(LQR_K1_INICIAL, LQR_K2_INICIAL);
  controlador.setReversa(PERMITIR_REVERSA);
  if (!controlador.setControllerType(CONTROLADOR_INICIAL)) {
    controlador.setControllerType(0);   // Ts distinto al de hinfCoeffs.h: se queda en PID
  }
}

void loop() {
  // Tareas sin requisito de tiempo estricto (cada iteracion)
  menu.processSerialCommands();
  planta.updateProfile();

  // Lazo de control a periodo fijo
  if (lazo.tick()) {
    static uint32_t contadorTelemetria = 0;

    planta.updateSensors();
    controlador.update();
    if (++contadorTelemetria >= TELEMETRIA_CADA_N_TICKS) {
      contadorTelemetria = 0;
      menu.transmitData(lazo.tickTimeUs());
    }

    lazo.endWork();
  }
}
