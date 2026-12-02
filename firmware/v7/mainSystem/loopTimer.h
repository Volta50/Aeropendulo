#ifndef LOOPTIMER_H
#define LOOPTIMER_H

#include <Arduino.h>

// Planificador de periodo fijo sin deriva, por sondeo de micros().
//   if (timer.tick()) { ...trabajo del periodo...; timer.endWork(); }
// Los ticks quedan anclados a multiplos de Ts (siguiente = anterior + Ts), asi que el
// retraso de una iteracion no se acumula. Si se pierde un periodo completo (el trabajo
// tardo mas que Ts), se cuenta un overrun y se re-ancla al tiempo actual.
class LoopTimer {
private:
    uint32_t _Ts_us;
    uint32_t _nextTick;
    uint32_t _tickStart;
    bool _started;

public:
    // Estadisticas (se ven con el comando I)
    uint32_t overruns;      // periodos perdidos
    uint32_t lastExecUs;    // duracion del ultimo trabajo
    uint32_t maxExecUs;     // peor caso desde el ultimo resetStats()
    uint32_t maxJitterUs;   // mayor retraso entre el tick teorico y el real

    explicit LoopTimer(uint32_t Ts_us) : _Ts_us(Ts_us), _nextTick(0), _tickStart(0), _started(false) {
        resetStats();
    }

    uint32_t periodUs() const { return _Ts_us; }
    float periodSec() const { return _Ts_us * 1e-6f; }

    bool tick() {
        uint32_t now = micros();
        if (!_started) {
            _started = true;
            _nextTick = now;
        }
        int32_t late = (int32_t)(now - _nextTick);
        if (late < 0) return false;

        if ((uint32_t)late > maxJitterUs) maxJitterUs = late;
        _tickStart = now;
        _nextTick += _Ts_us;
        if ((int32_t)(now - _nextTick) >= 0) {   // ya paso tambien el siguiente: overrun
            overruns++;
            _nextTick = now + _Ts_us;
        }
        return true;
    }

    void endWork() {
        lastExecUs = micros() - _tickStart;
        if (lastExecUs > maxExecUs) maxExecUs = lastExecUs;
    }

    uint32_t tickTimeUs() const { return _tickStart; }

    void resetStats() {
        overruns = 0; lastExecUs = 0; maxExecUs = 0; maxJitterUs = 0;
    }
};

#endif
