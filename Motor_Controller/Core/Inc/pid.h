#ifndef SIL_PID_H
#define SIL_PID_H

#ifdef _WIN32
#define PID_API __declspec(dllexport)
#else
#define PID_API
#endif

/* Stessi nomi del tuo main.c, con ingressi e tempo espliciti. */
PID_API void SetTunings(float Kp, float Ki, float Kd);
PID_API void ResetPID(void);
/* Input e Setpoint in RPM, dt in secondi, uscita PID non limitata. */
PID_API float Compute(float Input, float Setpoint, float dt);

#endif
