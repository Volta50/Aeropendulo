#include "plantController.h"
#include <math.h> // sin(), fabs(), PI

// El angulo del AS5600 (0..360) se pasa a un rango continuo [ANGULO_CONTINUO_MIN, +360): asi
// 180° (pendulo invertido) queda en el interior del rango y no en el salto de -180/+180.
const float ANGULO_CONTINUO_MIN = -90.0f;   // rango continuo: -90° .. 270°

// Zona de seguridad (en el rango continuo): fuera de [CORTE_NEG, CORTE_POS] el PID apaga el
// motor y se DETIENE (hay que mandar otro P/F). En v4 se reanudaba solo al salir de la zona,
// lo que producia un ciclo limite al pedir referencias cerca del corte.
const float ANGULO_CORTE_POS = 195.0f;      // 15° de margen sobre REF_MAX
const float ANGULO_CORTE_NEG = -60.0f;

// Rango de referencias admitidas [°]
const float REF_MIN = -55.0f;
const float REF_MAX = 180.0f;

// Por debajo de este torque la compensacion de zona muerta entra de forma gradual
// (rampa lineal de 0 a V_DZ) para no conmutar +-V_DZ cuando el torque pide cruzar por 0.
const float TAU_TRANSICION_DZ = 0.0002f;   // 0.2 mN m (~1 % del rango)

// Filtro EMA del giroscopio para el termino derivativo, definido por su constante de
// tiempo para que no cambie si se cambia Ts. 1.35 ms reproduce el alpha = 0.71 que usaba
// v4 con su periodo real de ~3.3 ms  (alpha = Ts / (tau + Ts)).
const float TAU_GYRO_S = 1.35e-3f;

static float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

plantController::plantController(plantStatus* plantaPtr) {
    _planta = plantaPtr;
    _currentMode = CTRL_NONE;
    _Kp = 1.0f; _Ki = 0.0f; _Kd = 0.0f;   // Se sobrescriben en setup() con setPID()
    _setpointAngle = 0.0f;
    _refFiltered = 0.0f;
    _tauPrefilter = 0.0f;
    _prefilterAuto = true;
    _maxSpeedPWM = 0.0f;
    _integral = 0.0f;
    _signoSaturacion = 0;
    _tauCmd = NAN;
    _filteredGz = 0.0f;
    setSamplingTime(0.004f);              // Se sobrescribe en setup() con el Ts del LoopTimer
    _seqCount = 0; _seqIndex = 0; _seqTimeMs = 0; _lastSeqTimeMs = 0;

    // Parametros fisicos
    _plantVoltage = 5.3f;
    _J = 4.4823e-04f;
    _mgl = 0.0107f;

    // Modelo del motor (tension -> torque), identificado con la rampa R5,10000,65
    // (telemetria/experimentos/rampa_02_2026-11-29_22-28-25.csv). RMSE = 0.19 mN m.
    _kTorque = 0.00375f;
    _vDeadZone = 0.699f;                                       // 13.2 % PWM
    _torqueSat = _kTorque * (_plantVoltage - _vDeadZone);      // 0.01726 N m (extrapolado)
}

void plantController::setSamplingTime(float Ts_seconds) {
    if (Ts_seconds <= 0.0f) return;
    _Ts = Ts_seconds;
    _alphaGyro = _Ts / (TAU_GYRO_S + _Ts);
}

void plantController::setPID(float Kp, float Ki, float Kd) {
    _Kp = Kp; _Ki = Ki; _Kd = Kd;
    updatePrefilterAuto();
}

// Prefiltro de referencia de 1er orden. Con derivada sobre la medida, el lazo cerrado tiene
// el cero del PI en s = -Ki/Kp, que es lo que produce el sobrepico. Un prefiltro con
// tau = Kp/Ki lo cancela exactamente (equivale a ponderar el setpoint del termino P con b = 0).
void plantController::setPrefilter(float tau) {
    if (tau < 0.0f) {
        _prefilterAuto = true;
        updatePrefilterAuto();
    } else {
        _prefilterAuto = false;
        _tauPrefilter = tau;
    }
}

void plantController::updatePrefilterAuto() {
    if (_prefilterAuto) _tauPrefilter = (_Ki > 0.0001f) ? (_Kp / _Ki) : 0.0f;
}

float plantController::anguloContinuo(float angulo360) {
    return (angulo360 >= ANGULO_CONTINUO_MIN + 360.0f) ? angulo360 - 360.0f : angulo360;
}

void plantController::resetPIDState() {
    _integral = 0.0f;
    _signoSaturacion = 0;
    _tauCmd = NAN;
    _filteredGz = -_planta->gz;   // Arranca el filtro en la medida actual (sin transitorio)
    _refFiltered = anguloContinuo(_planta->angulo_as5600);   // El prefiltro parte del angulo actual
}

void plantController::setTarget(float targetAngle, float maxSpeedPWM, ControlMode mode) {
    _setpointAngle = clampf(targetAngle, REF_MIN, REF_MAX);
    _maxSpeedPWM = clampf(maxSpeedPWM, 0.0f, 100.0f);
    // Solo se reinicia el estado al arrancar desde reposo. Si ya estaba controlando, el
    // prefiltro y la integral continuan: cambio de referencia sin saltos.
    if (_currentMode == CTRL_NONE) resetPIDState();
    _currentMode = mode;
}

void plantController::setSequence(float* angles, int count, uint32_t timePerRefMs, float maxSpeedPWM) {
    if (count <= 0 || timePerRefMs == 0) return; // Secuencia invalida: se ignora
    _seqCount = (count > MAX_SEQ_REFS) ? MAX_SEQ_REFS : count;
    for (int i = 0; i < _seqCount; i++) {
        _seqAngles[i] = angles[i];
    }
    _seqTimeMs = timePerRefMs;
    _seqIndex = 0;
    _lastSeqTimeMs = millis();

    setTarget(_seqAngles[0], maxSpeedPWM, CTRL_SEQUENCE);
}

void plantController::stop() {
    _currentMode = CTRL_NONE;
}

void plantController::update() {
    if (_currentMode == CTRL_NONE) return;

    if (_currentMode == CTRL_SEQUENCE) {
        // Se suma _seqTimeMs (en vez de millis()) para no acumular deriva entre pasos.
        if (millis() - _lastSeqTimeMs >= _seqTimeMs) {
            _lastSeqTimeMs += _seqTimeMs;
            if (_seqIndex < _seqCount - 1) {
                _seqIndex++;
                _setpointAngle = clampf(_seqAngles[_seqIndex], REF_MIN, REF_MAX);
            } else {
                // Fin de la secuencia (telemetria vuelve a estado 0). El PID sigue
                // sosteniendo el ultimo angulo; se detiene con S / E.
                _currentMode = CTRL_PID_POSITION;
            }
        }
    }

    PIDcontroller();
}

// =========================================================
// FUNCIONES PREVIAS AL PWM PARA RELACIONAR MAGNITUDES
// =========================================================
float plantController::PWM2Voltage(float duty_PWM) {
    return (duty_PWM / 100.0f) * _plantVoltage;
}

float plantController::Voltage2PWM(float voltage) {
    return (voltage / _plantVoltage) * 100.0f;
}

// Modelo directo: tau = k (|V| - V_DZ), saturado en _torqueSat (V = _plantVoltage)
float plantController::Voltage2Torque(float voltage) {
    float v_abs = fabs(voltage);
    if (v_abs > _plantVoltage) v_abs = _plantVoltage;
    float torque = (v_abs > _vDeadZone) ? _kTorque * (v_abs - _vDeadZone) : 0.0f;
    return (voltage < 0.0f) ? -torque : torque;
}

// Torque que entrega el motor con el PWM aplicado (ya saturado), segun el modelo.
// Signo: direccion -1 empuja hacia angulos positivos (igual que en PIDcontroller).
float plantController::getTorqueAplicado() {
    int dir = _planta->currentDirection;
    if (dir == 0) return 0.0f;
    float tau = Voltage2Torque(PWM2Voltage(_planta->currentDuty));
    return (dir == -1) ? tau : -tau;
}

// Inversa: V = V_DZ + tau / k  (compensa la zona muerta). Para |tau| < TAU_TRANSICION_DZ la
// tension crece linealmente desde 0 para que no haya un salto de +-V_DZ al cruzar por cero.
// No satura: el duty se limita despues con _maxSpeedPWM.
float plantController::Torque2Voltage(float torque) {
    float t_abs = fabs(torque);
    float voltage;
    if (t_abs >= TAU_TRANSICION_DZ) {
        voltage = _vDeadZone + t_abs / _kTorque;
    } else {
        voltage = t_abs * (_vDeadZone + TAU_TRANSICION_DZ / _kTorque) / TAU_TRANSICION_DZ;
    }
    return (torque < 0.0f) ? -voltage : voltage;
}

// =========================================================
// PID + COMPENSACION DE GRAVEDAD
// =========================================================
// Se ejecuta una vez por periodo Ts (LoopTimer), con los sensores recien leidos.
void plantController::PIDcontroller() {
    const float dt = _Ts;

    const float angulo = anguloContinuo(_planta->angulo_as5600);

    if (angulo > ANGULO_CORTE_POS || angulo < ANGULO_CORTE_NEG) {
        _planta->applyMotor(0.0, 0, false);
        _currentMode = CTRL_NONE;
        Serial.printf("CORTE DE SEGURIDAD a %.1f deg: PID detenido. Manda P para reanudar.\n", angulo);
        return;
    }

    // Prefiltro de referencia
    if (_tauPrefilter > 0.0f) {
        _refFiltered += (_setpointAngle - _refFiltered) * (dt / (_tauPrefilter + dt));
    } else {
        _refFiltered = _setpointAngle;
    }

    const float error_rad = (_refFiltered - angulo) * (PI / 180.0f);
    const float theta_rad = angulo * (PI / 180.0f);

    // Derivada sobre la medida (gyro filtrado): sin "derivative kick" al cambiar la referencia
    _filteredGz = _alphaGyro * (-_planta->gz) + (1.0f - _alphaGyro) * _filteredGz;
    const float theta_dot = _filteredGz;

    // Integral con anti-windup: no integra si la salida esta saturada y el error empuja hacia
    // esa misma saturacion (integracion condicional); ademas se limita su valor maximo.
    if (_Ki > 0.0001f) {
        if (_signoSaturacion * error_rad <= 0.0f) _integral += error_rad * dt;

        float max_torque = Voltage2Torque(PWM2Voltage(_maxSpeedPWM));
        float max_integral = (max_torque * 2.5f) / (_J * _Ki);
        _integral = clampf(_integral, -max_integral, max_integral);
    } else {
        _integral = 0.0f;
    }

    // Ley de control en torque
    float term_PID = _J * ((_Kp * error_rad) + (_Ki * _integral) - (_Kd * theta_dot));
    float comp_gravedad = _mgl * sinf(theta_rad);
    float tau_total = term_PID + comp_gravedad;
    _tauCmd = tau_total;

    // Traduccion a hardware
    float duty_calc = Voltage2PWM(Torque2Voltage(tau_total));
    _signoSaturacion = (duty_calc > _maxSpeedPWM) ? 1 : (duty_calc < -_maxSpeedPWM) ? -1 : 0;
    duty_calc = clampf(duty_calc, -_maxSpeedPWM, _maxSpeedPWM);

    float duty = fabs(duty_calc);
    int direction = (duty_calc >= 0.0f) ? -1 : 1;

    _planta->applyMotor(duty, direction, false);
}
