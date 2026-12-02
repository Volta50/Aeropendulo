#include "syncMenu.h"

SyncMenu::SyncMenu(plantStatus* plantaPtr, plantController* ctrlPtr, LoopTimer* lazoPtr) {
    _planta = plantaPtr;
    _controlador = ctrlPtr;
    _lazo = lazoPtr;
}

void SyncMenu::processSerialCommands() {
    static String inputBuffer = "";
    const unsigned int MAX_CMD_LEN = 200;   // Evita crecer sin limite si nunca llega fin de linea

    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (c == '\n' || c == '\r') {
            if (inputBuffer.length() > 0) {
                executeCommand(inputBuffer);
                inputBuffer = "";
            }
        } else if (inputBuffer.length() < MAX_CMD_LEN) {
            inputBuffer += c;
        }
    }
}

void SyncMenu::printGains() {
    // Texto ASCII: communicate.py lo separa de los paquetes binarios y lo muestra como [ESP32]
    const HinfCoeffs* h = _controlador->getHinf();
    if (_controlador->getControllerType() == CTRL_TIPO_LQR) {
        Serial.printf("Controlador C%d = LQR: K1=%.5f N m/rad  K2=%.6f N m s/rad | prefiltro tau=%.3f s (%s)\n",
                      CTRL_TIPO_LQR, _controlador->getLqrK1(), _controlador->getLqrK2(),
                      _controlador->getPrefilterTau(), _controlador->isPrefilterAuto() ? "auto" : "manual");
    } else if (h == nullptr) {
        Serial.printf("Controlador C0 = PID: Kp=%.3f Ki=%.3f Kd=%.3f | prefiltro tau=%.3f s (%s)\n",
                      _controlador->getKp(), _controlador->getKi(), _controlador->getKd(),
                      _controlador->getPrefilterTau(), _controlador->isPrefilterAuto() ? "auto Kp/Ki" : "manual");
    } else {
        Serial.printf("Controlador C%d = H-inf '%s': k0=%.5f D=%.5f cS=%.5f orden=%d | prefiltro tau=%.3f s (%s)\n",
                      _controlador->getControllerType(), h->nombre, h->k0, h->D, h->cS, h->nF + 1,
                      _controlador->getPrefilterTau(), _controlador->isPrefilterAuto() ? "auto" : "manual");
        Serial.printf("  (PID en espera: Kp=%.3f Ki=%.3f Kd=%.3f)\n",
                      _controlador->getKp(), _controlador->getKi(), _controlador->getKd());
    }
}

void SyncMenu::printControllers() {
    Serial.printf("Reversa del motor: %s\n", _controlador->getReversa() ? "permitida" : "NO (torque >= 0)");
    Serial.printf("Controladores: C0 = PID");
    for (int i = 0; i < HINF_NUM_JUEGOS; i++) Serial.printf(" | C%d = H-inf '%s'", i + 1, HINF_JUEGOS[i].nombre);
    Serial.printf(" | C%d = LQR", CTRL_TIPO_LQR);
    Serial.printf("  (activo: C%d)\n", _controlador->getControllerType());
}

void SyncMenu::printLoopInfo() {
    // Tiempos del lazo de control desde el ultimo I. exec_max debe quedar bien por debajo de Ts.
    Serial.printf("Lazo: Ts=%lu us | exec ultimo=%lu us, max=%lu us | jitter max=%lu us | overruns=%lu\n",
                  (unsigned long)_lazo->periodUs(), (unsigned long)_lazo->lastExecUs,
                  (unsigned long)_lazo->maxExecUs, (unsigned long)_lazo->maxJitterUs,
                  (unsigned long)_lazo->overruns);
    _lazo->resetStats();
}

void SyncMenu::stopAll(bool eStop) {
    _controlador->stop();                 // Detiene el PID o la secuencia activa
    _planta->stopProfile();               // Detiene cualquier rampa en curso
    _planta->applyMotor(0.0, 0, eStop);   // Coast (S) o freno en corto (E)
}

void SyncMenu::executeCommand(String input) {
    input.trim();
    if (input.length() == 0) return;
    char cmd = toupper(input.charAt(0));

    if (cmd == 'Z') {
        stopAll(false);
        _planta->calibrateSensors();      // Nuevo cero con el sistema en reposo
    }
    else if (cmd == 'S') {
        stopAll(false);
    }
    else if (cmd == 'E') {
        stopAll(true);
    }
    else if (cmd == 'P') {
        // Formato: P<angulo>[,<pwm_max%>]
        _planta->stopProfile();
        int comaIdx = input.indexOf(',');
        float target = 0;
        float maxPWM = 100.0;
        if (comaIdx != -1) {
            target = input.substring(1, comaIdx).toFloat();
            maxPWM = input.substring(comaIdx + 1).toFloat();
        } else {
            target = input.substring(1).toFloat();
        }
        _controlador->setTarget(target, maxPWM, CTRL_PID_POSITION);
    }
    else if (cmd == 'F') {
        // Formato: F<ang1>,<ang2>,...,<angN>,<t_ms>   (max. MAX_SEQ_REFS referencias)
        // Ej: F20,30,50,70,10,2000 -> 20°,30°,50°,70°,10° con 2000 ms en cada una
        _planta->stopProfile();

        float angles[MAX_SEQ_REFS];
        int count = 0;
        int startIdx = 1;
        int commaIdx = input.indexOf(',', startIdx);

        while (commaIdx != -1 && count < MAX_SEQ_REFS) {
            angles[count] = input.substring(startIdx, commaIdx).toFloat();
            count++;
            startIdx = commaIdx + 1;
            commaIdx = input.indexOf(',', startIdx);
        }

        // El último valor es el tiempo. Si aún quedaban comas hubo demasiadas referencias: se rechaza.
        if (commaIdx == -1 && count > 0 && startIdx < (int)input.length()) {
            uint32_t t_ms = input.substring(startIdx).toInt();
            _controlador->setSequence(angles, count, t_ms, 100.0f); // ignora t_ms = 0
        } else {
            Serial.println("Secuencia F invalida.");
        }
    }
    else if (cmd == 'H' || cmd == 'A') {
        // Manual: H<pwm%> horario, A<pwm%> antihorario
        _controlador->stop();
        _planta->stopProfile();
        if (input.length() > 1) {
            float pwr = input.substring(1).toFloat();
            int dir = (cmd == 'H') ? 1 : -1;
            _planta->applyMotor(pwr, dir, false);
        }
    }
    else if (cmd == 'R' || cmd == 'D' || cmd == 'T') {
        // Formato: R|D|T<paso%>,<t_escalon_ms>[,<pwm_max%>]
        //   R = rampa ascendente, D = descendente, T = sube y baja (triangular)
        _controlador->stop();
        _planta->stopProfile();

        MotorProfile tipo = PROFILE_RAMP;
        if (cmd == 'D') tipo = PROFILE_RAMP_DOWN;
        else if (cmd == 'T') tipo = PROFILE_RAMP_UPDOWN;

        int c1 = input.indexOf(',');
        int c2 = input.indexOf(',', c1 + 1);

        if (c1 != -1) {
            float stepSize     = input.substring(1, c1).toFloat();
            uint32_t stepTime  = (c2 != -1) ? input.substring(c1 + 1, c2).toInt()
                                            : input.substring(c1 + 1).toInt();
            float maxDuty      = (c2 != -1) ? input.substring(c2 + 1).toFloat() : 100.0f;
            _planta->startRamp(stepSize, stepTime, maxDuty, -1, tipo);
        }
    }
    else if (cmd == 'K') {
        // Formato: K<kp>,<ki>,<kd>   (Ej: K60,45,40)
        int c1 = input.indexOf(',');
        int c2 = (c1 != -1) ? input.indexOf(',', c1 + 1) : -1;
        int c3 = (c2 != -1) ? input.indexOf(',', c2 + 1) : -1;

        if (c1 != -1 && c2 != -1 && c3 == -1) {
            float kp = input.substring(1, c1).toFloat();
            float ki = input.substring(c1 + 1, c2).toFloat();
            float kd = input.substring(c2 + 1).toFloat();
            _controlador->setPID(kp, ki, kd);
        } else {
            Serial.println("Formato K invalido. Uso: K<kp>,<ki>,<kd>");
        }
        printGains();
    }
    else if (cmd == 'L') {
        // Formato: L<k1>,<k2>   ganancias del LQR en N m/rad y N m s/rad (Ej: L0.02865,0.005017)
        int c1 = input.indexOf(',');
        if (c1 != -1 && input.indexOf(',', c1 + 1) == -1) {
            _controlador->setLQR(input.substring(1, c1).toFloat(), input.substring(c1 + 1).toFloat());
        } else {
            Serial.println("Formato L invalido. Uso: L<k1>,<k2>");
        }
        printGains();
    }
    else if (cmd == 'G') {
        printGains();
    }
    else if (cmd == 'W') {
        // Prefiltro de referencia: W -> automatico (Kp/Ki), W0 -> apagado, W<tau_s> -> manual
        _controlador->setPrefilter(input.length() > 1 ? input.substring(1).toFloat() : -1.0f);
        printGains();
    }
    else if (cmd == 'I') {
        printLoopInfo();
    }
    else if (cmd == 'C') {
        // Seleccion de controlador: C -> lista, C0 -> PID, C1..Cn -> H-inf (juegos de hinfCoeffs.h)
        // Se puede cambiar con el lazo activo (cambio sin salto).
        if (input.length() > 1) {
            String arg = input.substring(1);
            arg.trim();
            bool numero = arg.length() > 0;
            for (unsigned int i = 0; i < arg.length(); i++) numero = numero && isDigit(arg.charAt(i));
            if (!numero || !_controlador->setControllerType(arg.toInt())) {
                Serial.printf("Controlador invalido: '%s'. Uso: C0 = PID, C1..C%d = H-inf, C%d = LQR\n",
                              arg.c_str(), HINF_NUM_JUEGOS, CTRL_TIPO_LQR);
            }
        }
        printControllers();
        printGains();
    }
}

void SyncMenu::transmitData(uint32_t sampleTimeUs) {
    SensorDataPacket packet;
    packet.header[0] = 0xAA;
    packet.header[1] = 0xBB;
    packet.timestamp = sampleTimeUs;
    packet.pwm = _planta->currentDuty;
    packet.angulo = _planta->angulo_as5600;
    packet.ax = _planta->ax;
    packet.ay = _planta->ay;
    packet.az = _planta->az;
    packet.gx = _planta->gx;
    packet.gy = _planta->gy;
    packet.gz = _planta->gz;
    packet.ref = _controlador->getSetpoint();
    packet.tauCmd = _controlador->getTorqueCmd();
    packet.tauAplicado = _controlador->getTorqueAplicado();

    // Estado: perfil de motor (1=escalon, 2/3/4=rampas) o secuencia de referencias PID (5)
    uint8_t estado = (uint8_t)_planta->getProfile();
    if (estado == 0 && _controlador->isSequenceActive()) estado = ESTADO_SECUENCIA;
    packet.estado = estado;

    packet.footer = 0xCC;

    Serial.write((uint8_t*)&packet, sizeof(packet));
}
