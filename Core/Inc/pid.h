#ifndef PID_H
#define PID_H

/*
 * Parallel-form PID controller with integral clamping (anti-windup) and
 * output saturation.  One instance per controlled axis.
 *
 * Discrete update (see PID_Compute): forward-Euler integral and
 * backward-difference derivative, both on the error signal, at a fixed dt.
 */
typedef struct {
    float kp;             /* proportional gain                                  */
    float ki;             /* integral gain                                      */
    float kd;             /* derivative gain                                    */
    float integral;       /* running integral accumulator (state)              */
    float prev_error;     /* previous error, for the derivative term (state)   */
    float integral_limit; /* integral clamped to ±this value (anti-windup)     */
    float output_limit;   /* final output clamped to ±this value (saturation)  */
} PID_t;

/* Set gains and limits, and zero the controller state (integral, prev_error). */
void  PID_Init   (PID_t *pid, float kp, float ki, float kd,
                  float integral_limit, float output_limit);

/* Advance the controller one step and return the clamped control output.
   error = setpoint - measurement; dt is the step time in seconds. */
float PID_Compute(PID_t *pid, float setpoint, float measurement, float dt);

/* Clear the integral and derivative history (call on mode/setpoint changes). */
void  PID_Reset  (PID_t *pid);

#endif /* PID_H */
