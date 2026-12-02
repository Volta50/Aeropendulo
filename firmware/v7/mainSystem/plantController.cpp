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

// Prefiltro automatico del LQR [s]: suaviza los escalones grandes para que el error no sature el motor
const float LQR_TAU_PREFILTRO = 0.5f;

static float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

static float mediana3(float a, float b, float c) {
    return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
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
    _gzHist[0] = _gzHist[1] = 0.0f;
    _permitirReversa = false;             // Se sobrescribe en setup() con setReversa()
    _tipoControl = CTRL_TIPO_PID;
    _hinf = nullptr;
    _tauLin = 0.0f;
    _lastErrorRad = 0.0f;
    _lqrK1 = 0.0f; _lqrK2 = 0.0f;         // Se sobrescriben en setup() con setLQR()
    resetHinfState();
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

void plantController::setLQR(float K1, float K2) {
    _lqrK1 = K1; _lqrK2 = K2;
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
    if (!_prefilterAuto) return;
    if (_tipoControl == CTRL_TIPO_LQR) {
        _tauPrefilter = LQR_TAU_PREFILTRO;
    } else if (_hinf != nullptr) {
        // H-inf de 1 grado de libertad: el prefiltro quita el sobrepico que da el pico de T
        _tauPrefilter = _hinf->tauPrefiltro;
    } else {
        _tauPrefilter = (_Ki > 0.0001f) ? (_Kp / _Ki) : 0.0f;
    }
}

float plantController::anguloContinuo(float angulo360) {
    return (angulo360 >= ANGULO_CONTINUO_MIN + 360.0f) ? angulo360 - 360.0f : angulo360;
}

void plantController::resetHinfState() {
    _hinfXs = 0.0f;
    for (int i = 0; i < HINF_MAX_FAST; i++) _hinfXf[i] = 0.0f;
}

void plantController::resetPIDState() {
    _integral = 0.0f;
    resetHinfState();
    _tauLin = 0.0f;
    _lastErrorRad = 0.0f;
    _signoSaturacion = 0;
    _tauCmd = NAN;
    _filteredGz = -_planta->gz;   // Arranca el filtro en la medida actual (sin transitorio)
    _gzHist[0] = _gzHist[1] = _filteredGz;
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

float plantController::maxTorque() {
    return Voltage2Torque(PWM2Voltage(_maxSpeedPWM));
}

bool plantController::setControllerType(int tipo) {
    if (tipo < CTRL_TIPO_PID || tipo > CTRL_TIPO_LQR) return false;

    const bool esLQR = (tipo == CTRL_TIPO_LQR);
    const HinfCoeffs* h = (tipo == CTRL_TIPO_PID || esLQR) ? nullptr : &HINF_JUEGOS[tipo - 1];
    if (h != nullptr) {
        // Los coeficientes estan discretizados para un Ts concreto
        if (fabsf(h->tsDiseno - _Ts) > 1e-6f || h->nF < 0 || h->nF > HINF_MAX_FAST) {
            Serial.printf("H-inf '%s' discretizado con Ts=%.4f s, el lazo usa Ts=%.4f s. "
                          "Regenera hinfCoeffs.h (python/analisis/hinf_coeficientes.py).\n",
                          h->nombre, h->tsDiseno, _Ts);
            return false;
        }
    }

    if (_currentMode != CTRL_NONE) {
        // Cambio sin salto: el nuevo controlador arranca dando el mismo torque (sin gravedad)
        // que el anterior en el ultimo ciclo. Todo se carga en su estado lento/integral.
        const float e = _lastErrorRad;
        const float limTorque = 2.5f * maxTorque();
        if (esLQR) {
            // El LQR no tiene estado: el torque salta a K1*e - K2*theta_dot
        } else if (h == nullptr) {
            if (_Ki > 0.0001f) {
                float max_integral = limTorque / (_J * _Ki);
                _integral = clampf((_tauLin / _J - _Kp * e + _Kd * _filteredGz) / _Ki,
                                   -max_integral, max_integral);
            } else {
                _integral = 0.0f;
            }
        } else {
            resetHinfState();
            float lim = limTorque / fabsf(h->cS);
            _hinfXs = clampf((_tauLin - (h->k0 + h->D) * e) / h->cS, -lim, lim);
        }
    } else {
        resetPIDState();
    }

    _tipoControl = tipo;
    _hinf = h;
    updatePrefilterAuto();
    return true;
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

    const float angulo = anguloContinuo(_planta->angulo_as5600);

    if (angulo > ANGULO_CORTE_POS || angulo < ANGULO_CORTE_NEG) {
        _planta->applyMotor(0.0, 0, false);
        _currentMode = CTRL_NONE;
        Serial.printf("CORTE DE SEGURIDAD a %.1f deg: control detenido. Manda P para reanudar.\n", angulo);
        return;
    }

    // Prefiltro de referencia (comun a PID y H-inf)
    const float dt = _Ts;
    if (_tauPrefilter > 0.0f) {
        _refFiltered += (_setpointAngle - _refFiltered) * (dt / (_tauPrefilter + dt));
    } else {
        _refFiltered = _setpointAngle;
    }

    // Filtro del gyro: lo usan PID y LQR, corre siempre para que el cambio de controlador sea sin salto.
    // 1) Mediana de 3: el MPU6050 da lecturas falsas de UNA muestra (p. ej. -4.5 rad/s entre dos de -0.5,
    //    registro v7 2026-12-02_12-56-45). Con K2 del LQR eso pedia torque negativo -> el motor se invertia
    //    un tick al 55-70 %. La mediana las elimina con 1 tick de retardo como maximo.
    // 2) EMA con constante de tiempo TAU_GYRO_S.
    const float gz = -_planta->gz;
    const float gzMed = mediana3(gz, _gzHist[0], _gzHist[1]);
    _gzHist[1] = _gzHist[0];
    _gzHist[0] = gz;
    _filteredGz = _alphaGyro * gzMed + (1.0f - _alphaGyro) * _filteredGz;

    if (_tipoControl == CTRL_TIPO_LQR) {
        LQRcontroller(angulo);
    } else if (_hinf != nullptr) {
        HinfController(angulo);
    } else {
        PIDcontroller(angulo);
    }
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
// Signo: direccion -1 empuja hacia angulos positivos (igual que en applyTorque).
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
// Se ejecuta una vez por periodo Ts (LoopTimer), con los sensores recien leidos, despues del
// corte de seguridad, el prefiltro y el filtro del gyro (update()).
void plantController::PIDcontroller(float angulo) {
    const float dt = _Ts;

    const float error_rad = (_refFiltered - angulo) * (PI / 180.0f);
    const float theta_rad = angulo * (PI / 180.0f);
    _lastErrorRad = error_rad;

    // Derivada sobre la medida (gyro filtrado en update()): sin "derivative kick"
    const float theta_dot = _filteredGz;

    // Integral con anti-windup: no integra si la salida esta saturada y el error empuja hacia
    // esa misma saturacion (integracion condicional); ademas se limita su valor maximo.
    if (_Ki > 0.0001f) {
        if (_signoSaturacion * error_rad <= 0.0f) _integral += error_rad * dt;

        float max_integral = (maxTorque() * 2.5f) / (_J * _Ki);
        _integral = clampf(_integral, -max_integral, max_integral);
    } else {
        _integral = 0.0f;
    }

    // Ley de control en torque
    float term_PID = _J * ((_Kp * error_rad) + (_Ki * _integral) - (_Kd * theta_dot));
    float comp_gravedad = _mgl * sinf(theta_rad);
    _tauLin = term_PID;
    applyTorque(term_PID + comp_gravedad);
}

// =========================================================
// H-INFINITO (d_i / d_o) + COMPENSACION DE GRAVEDAD + RESORTE VIRTUAL
// =========================================================
// tau = mgl*sin(theta) + k0*e + K(z)*e
// Con la gravedad compensada la planta es 1/(J s^2 + b s); el resorte virtual k0 = mgl*cos(th0)
// la convierte en 1/(J s^2 + b s + k0), que es la planta con la que se diseño K (Hinf_dido.m)
// en th0 = 50°. Asi el lazo lineal es el del diseño en cualquier angulo, no solo en th0.
// K(z) = D + modo lento (aS, bS, cS) + parte rapida (AF, BF, CF), ver hinfCoeffs.h.
void plantController::HinfController(float angulo) {
    const HinfCoeffs& h = *_hinf;

    const float e = (_refFiltered - angulo) * (PI / 180.0f);
    const float theta_rad = angulo * (PI / 180.0f);
    _lastErrorRad = e;

    // Salida (usa los estados del ciclo anterior: forma ZOH y[k] = C x[k] + D e[k])
    float uK = h.D * e + h.cS * _hinfXs;
    for (int i = 0; i < h.nF; i++) uK += h.CF[i] * _hinfXf[i];

    _tauLin = h.k0 * e + uK;
    applyTorque(_tauLin + _mgl * sinf(theta_rad));   // actualiza _signoSaturacion

    // Modo lento con anti-windup: no avanza si la salida satura y el modo empuja hacia esa
    // misma saturacion (el equivalente a la integracion condicional del PID); ademas se limita.
    const float signoModo = (h.cS >= 0.0f) ? 1.0f : -1.0f;
    if (_signoSaturacion * e * signoModo <= 0.0f) _hinfXs = h.aS * _hinfXs + h.bS * e;
    const float limXs = (maxTorque() * 2.5f) / fabsf(h.cS);
    _hinfXs = clampf(_hinfXs, -limXs, limXs);

    // Parte rapida
    float xn[HINF_MAX_FAST];
    for (int i = 0; i < h.nF; i++) {
        float acc = h.BF[i] * e;
        for (int k = 0; k < h.nF; k++) acc += h.AF[i][k] * _hinfXf[k];
        xn[i] = acc;
    }
    for (int i = 0; i < h.nF; i++) _hinfXf[i] = xn[i];
}

// =========================================================
// LQR + COMPENSACION DE GRAVEDAD
// =========================================================
// Con la gravedad compensada la planta es J th'' + b th' = v  ->  A = [0 1; 0 -b/J], B = [0; 1/J]
// (lqr_aero.m). Estado x = [theta - ref; theta_dot], v = -K x:
//   tau = mgl*sin(theta) + K1*e - K2*theta_dot,   e = ref_filtrada - theta
// theta_dot es el gyro filtrado (igual que la derivada del PID). Sin integrador: la friccion de
// Coulomb o un error en mgl dejan un pequeño error en estado estacionario.
void plantController::LQRcontroller(float angulo) {
    const float e = (_refFiltered - angulo) * (PI / 180.0f);
    const float theta_rad = angulo * (PI / 180.0f);
    _lastErrorRad = e;

    _tauLin = _lqrK1 * e - _lqrK2 * _filteredGz;
    applyTorque(_tauLin + _mgl * sinf(theta_rad));
}

// Torque pedido -> PWM (modelo del motor), saturacion y direccion. Comun a PID, H-inf y LQR.
// Sin reversa (_permitirReversa = false) el torque se limita a >= 0: la helice solo empuja en un
// sentido (tau_min = 0, como en el modelo de MATLAB). Ese limite cuenta como saturacion inferior
// (_signoSaturacion = -1) para que el anti-windup del PID y del H-inf no integre hacia abajo
// mientras el motor esta en 0.
void plantController::applyTorque(float tauTotal) {
    _tauCmd = tauTotal;

    const bool satInferior = !_permitirReversa && tauTotal < 0.0f;
    if (satInferior) tauTotal = 0.0f;

    float duty_calc = Voltage2PWM(Torque2Voltage(tauTotal));
    _signoSaturacion = (duty_calc > _maxSpeedPWM) ? 1
                     : (duty_calc < -_maxSpeedPWM || satInferior) ? -1 : 0;
    duty_calc = clampf(duty_calc, -_maxSpeedPWM, _maxSpeedPWM);

    float duty = fabs(duty_calc);
    int direction = (duty_calc >= 0.0f) ? -1 : 1;

    _planta->applyMotor(duty, direction, false);
}
