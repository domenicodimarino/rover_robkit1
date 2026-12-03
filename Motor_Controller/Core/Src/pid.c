#include "pid.h"

/* Stato persistente: corrisponde alle variabili del tuo main.c. */
static float errSum, lastErr;
static float kp, ki, kd;

void SetTunings(float Kp, float Ki, float Kd)
{
    /* Questa funzione era gia' corretta nel tuo codice. */
    kp = Kp;
    ki = Ki;
    kd = Kd;
}

void ResetPID(void)
{
    errSum = 0.0f;
    lastErr = 0.0f;
}

float Compute(float Input, float Setpoint, float dt)
{
    /* Come nel main.c, ma il tempo simulato arriva da Python in secondi. */
    float timeChange = dt;
    if (timeChange <= 0.0f) return 0.0f;

    float error = Setpoint - Input;
    errSum += error * timeChange;
    float dErr = (error - lastErr) / timeChange;

    float Output = kp * error + ki * errSum + kd * dErr;

    lastErr = error;
    return Output;
}
