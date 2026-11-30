#ifndef PLANTSTATUS_H
#define PLANTSTATUS_H

#include <Arduino.h>
#include <Wire.h>
#include "systemConfig.h"

// Enumerador para la máquina de estados de los perfiles
// PROFILE_RAMP = ascendente, PROFILE_RAMP_DOWN = descendente, PROFILE_RAMP_UPDOWN = sube y baja
enum MotorProfile { PROFILE_NONE, PROFILE_STEP, PROFILE_RAMP, PROFILE_RAMP_DOWN, PROFILE_RAMP_UPDOWN };

class plantStatus {
private:
    SystemConfig* _sys; 

    uint32_t _Ts_ms;
    // Variables para calibración (Zero offset)
    float offset_angulo, offset_ax, offset_ay, offset_az, offset_gx, offset_gy, offset_gz;
    // Ajustes PWM
    uint32_t currentFreq;

    // Variables para generador de perfiles
    MotorProfile _currentProfile;
    uint32_t _profileStartTime;
    uint32_t _profileDuration;
    float _profileStartDuty;
    float _profileEndDuty;
    int _profileDirection;
    float _profileStepSize;
    uint32_t _profileStepTime;   // Duracion de cada escalon (ms)
    uint32_t _profileNumLevels;  // Niveles distintos de la rampa ascendente (N)

    bool _isRampProfile() const;
    float _rampDuty(uint32_t stepIndex) const;  // PWM del escalon 'stepIndex' segun el tipo de rampa

public:
    float angulo_as5600; 
    float ax, ay, az, gx, gy, gz; 
    float currentDuty;
    int currentDirection;     // 1 horario, -1 antihorario, 0 libre/freno (para telemetria)

    plantStatus(SystemConfig* sysPtr); 
    
    // Control de Motor Integrado
    void applyMotor(float duty, int direction, bool eStop = false); //
    
    // Generador de Perfiles no bloqueantes
    void stopProfile();
    void startStep(float targetDuty, int direction, uint32_t duration_ms);
    // Rampa escalonada con niveles stepSize, 2*stepSize, ... hasta maxDuty (el ultimo se satura a maxDuty).
    //   type = PROFILE_RAMP        -> asciende:   L1 ... LN
    //   type = PROFILE_RAMP_DOWN   -> desciende:  LN ... L1
    //   type = PROFILE_RAMP_UPDOWN -> sube y baja: L1 ... LN ... L1 (el pico dura un solo escalon)
    void startRamp(float stepSize, uint32_t stepTime_ms, float maxDuty = 100.0f, int direction = -1,
                   MotorProfile type = PROFILE_RAMP);
    void updateProfile();
    MotorProfile getProfile() const { return _currentProfile; } // 0=NONE, 1=STEP, 2=RAMP, 3=RAMP_DOWN, 4=RAMP_UPDOWN
    
    // Métodos de Sensores
    void readAS5600(); 
    void readMPU6050(); 
    void updateSensors(); 
    void calibrateSensors(); 

    void setSamplingTime(uint32_t Ts_ms);

};

#endif