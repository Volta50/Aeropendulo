#ifndef PLANTCONTROLLER_H
#define PLANTCONTROLLER_H

#include <Arduino.h>
#include "plantStatus.h"
#include "hinfCoeffs.h"

// Lista de modos para el método setTarget
enum ControlMode { CTRL_NONE, CTRL_PID_POSITION, CTRL_SEQUENCE };

// Codigo de 'estado' que se transmite por telemetria mientras corre una secuencia (comando F)
// (0 = ninguno, 1 = escalon, 2 = rampa, 3 = rampa descendente, 4 = rampa triangular
//  -> definidos por MotorProfile en plantStatus.h; la secuencia usa el siguiente codigo libre)
const uint8_t ESTADO_SECUENCIA = 5;

const int MAX_SEQ_REFS = 20;

// Tipo de controlador (comando C): CTRL_TIPO_PID, 1..HINF_NUM_JUEGOS = H-inf con HINF_JUEGOS[tipo-1],
// CTRL_TIPO_LQR = LQR (el siguiente numero libre: C3 con los 2 juegos H-inf actuales)
const int CTRL_TIPO_PID = 0;
const int CTRL_TIPO_LQR = HINF_NUM_JUEGOS + 1;

class plantController {
private:
    plantStatus* _planta;

    // Ganancias del PID (unico set). Se multiplican por _J -> salida en torque.
    float _Kp, _Ki, _Kd;

    float _Ts;                   // Periodo fijo del lazo [s]
    float _alphaGyro;            // Coeficiente del filtro del gyro (derivado de _Ts)

    float _setpointAngle;        // Referencia objetivo [°] (la que se pide con P / F)
    float _refFiltered;          // Referencia tras el prefiltro [°] (la que ve el PID)
    float _tauPrefilter;         // Constante de tiempo del prefiltro [s] (0 = sin prefiltro)
    bool _prefilterAuto;         // true: _tauPrefilter = Kp/Ki (cancela el cero del PI)
    float _maxSpeedPWM, _integral;
    float _tauCmd;               // Torque pedido por la ley de control antes de saturar [N m]
    int _signoSaturacion;        // +1 / -1 si la salida quedo saturada en el ciclo anterior, 0 si no
    float _filteredGz;           // Filtro pasa-bajos del gyro para el termino derivativo
    float _gzHist[2];            // 2 muestras anteriores del gyro (mediana de 3: quita picos sueltos)
    bool _permitirReversa;       // false: torque minimo 0 (helice en un solo sentido, como el modelo)
    ControlMode _currentMode;

    // Seleccion de controlador (comando C)
    int _tipoControl;            // CTRL_TIPO_PID o indice+1 del juego H-inf
    const HinfCoeffs* _hinf;     // juego H-inf activo (nullptr con PID)
    float _hinfXs;               // estado del modo lento (casi integrador) del H-inf
    float _hinfXf[HINF_MAX_FAST];// estados de la parte rapida del H-inf
    float _tauLin;               // torque de la ley de control sin la gravedad [N m] (cambio sin salto)
    float _lastErrorRad;         // ultimo error usado [rad] (cambio sin salto)

    // LQR (lqr_aero.m): tau = mgl*sin(theta) + K1*e - K2*theta_dot   [N m]
    float _lqrK1;                // [N m / rad]
    float _lqrK2;                // [N m s / rad]

    // Variables para el generador de secuencias (comando F)
    float _seqAngles[MAX_SEQ_REFS];
    int _seqCount;
    int _seqIndex;
    uint32_t _seqTimeMs;
    uint32_t _lastSeqTimeMs;

    // Parametros fisicos usados por el controlador
    float _plantVoltage;         // Tension de alimentacion del puente H [V]
    float _J;                    // Inercia [kg m^2]
    float _mgl;                  // Par gravitacional maximo [N m]
    // Otros medidos (referencia): m1 = m2 = 0.012 kg, l1 = 0.159 m, l2 = 0.068 m

    // Modelo motor: tau = _kTorque * (|V| - _vDeadZone)   (python/analisis/curva_torque_rampa.py)
    float _kTorque;              // [N m / V]
    float _vDeadZone;            // [V] tension por debajo de la cual el motor no da torque
    float _torqueSat;            // [N m] torque a 100 % PWM (= _kTorque * (_plantVoltage - _vDeadZone))

    void resetPIDState();        // reinicia el estado de PID y H-inf (arranque desde reposo)
    void resetHinfState();
    void updatePrefilterAuto();
    static float anguloContinuo(float angulo360);   // 0..360 -> -90..270
    void PIDcontroller(float angulo);
    void HinfController(float angulo);
    void LQRcontroller(float angulo);
    void applyTorque(float tauTotal);   // torque -> PWM, saturacion y _signoSaturacion
    float maxTorque();                  // torque disponible con _maxSpeedPWM [N m]

    // Funciones matemáticas auxiliares
    float PWM2Voltage(float duty_PWM);
    float Voltage2PWM(float voltage);
    float Voltage2Torque(float voltage);
    float Torque2Voltage(float torque);

public:
    plantController(plantStatus* plantaPtr);

    // Periodo fijo con el que se llama update() (lo fija el LoopTimer del .ino)
    void setSamplingTime(float Ts_seconds);
    float getSamplingTime() const { return _Ts; }

    // Ganancias del PID (comando K<kp>,<ki>,<kd>)
    void setPID(float Kp, float Ki, float Kd);
    float getKp() const { return _Kp; }
    float getKi() const { return _Ki; }
    float getKd() const { return _Kd; }
    float getTorqueSat() const { return _torqueSat; }

    // Reversa del motor: false -> el torque pedido se limita a >= 0 (saturacion inferior con anti-windup)
    void setReversa(bool permitir) { _permitirReversa = permitir; }
    bool getReversa() const { return _permitirReversa; }

    // Ganancias del LQR (comando L<k1>,<k2>), en N m/rad y N m s/rad (K de lqr_aero.m)
    void setLQR(float K1, float K2);
    float getLqrK1() const { return _lqrK1; }
    float getLqrK2() const { return _lqrK2; }

    // Seleccion de controlador (comando C<n>): 0 = PID, 1..HINF_NUM_JUEGOS = H-inf, CTRL_TIPO_LQR = LQR.
    // Con el lazo activo el cambio es sin salto (se inicializa el estado del nuevo controlador).
    // Devuelve false si el tipo no existe o el juego H-inf se discretizo con otro Ts.
    bool setControllerType(int tipo);
    int getControllerType() const { return _tipoControl; }
    const HinfCoeffs* getHinf() const { return _hinf; }

    // Telemetria de torque [N m]
    float getTorqueCmd() const { return (_currentMode == CTRL_NONE) ? NAN : _tauCmd; }  // antes de saturar
    float getTorqueAplicado();   // segun el modelo del motor con el PWM realmente aplicado (saturado)

    // Prefiltro de referencia (comando W): tau < 0 -> automatico, 0 -> apagado, > 0 -> manual [s]
    // Automatico: Kp/Ki con PID, HinfCoeffs::tauPrefiltro con H-inf
    void setPrefilter(float tau);
    float getPrefilterTau() const { return _tauPrefilter; }
    bool isPrefilterAuto() const { return _prefilterAuto; }

    // Configurador general de objetivos
    void setTarget(float targetAngle, float maxSpeedPWM, ControlMode mode = CTRL_PID_POSITION);

    // Configurador de secuencias de referencia (Comando F)
    void setSequence(float* angles, int count, uint32_t timePerRefMs, float maxSpeedPWM);

    void stop();

    // Referencia activa (NAN si el PID no esta controlando)
    float getSetpoint() const { return (_currentMode == CTRL_NONE) ? NAN : _setpointAngle; }

    // true mientras la secuencia de referencias (comando F) esta en curso
    bool isSequenceActive() const { return _currentMode == CTRL_SEQUENCE; }

    // Despachador maestro: llamar exactamente una vez por periodo Ts
    void update();
};

#endif
