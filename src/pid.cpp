/* pid.cpp - Implementation of a simple PID controller

This library was developed to provide a simple, reusable PID controller
for C++ projects.  It is designed to be platform-agnostic, allowing it to
be used in various environments including Arduino, desktop applications,
and embedded systems.

It works using a class system. By creating an instance of the PIDController
class, you can set PID coefficients, bounding values, and retrieve outputs.

The output values can be delivered by accessing the output attribute
after calling the tick(set_point, feedback) method, which performs the PID calculation based
on the current feedback.
*/

#include "pid.h"

PID::PID(const Param &_param) : param(_param) {
    PID::setGains(_param.kp, _param.ki, _param.kd);     // Set gains
    PID::setOutputLimits(_param.min_output, _param.max_output);     // Set anti-windup
    last_updated_millis = millis();     // Set last tick time
    n = _param.n;   // Derivative term filter
    memset(buffer, 0, 4u*sizeof(double));   // Reset buffer
}

double PID::tick(double set_point, double feedback) {
    float error = set_point - feedback;

    // Calculate elapsed time to compute derived gains
    float current_millis = millis();
    float elapsed_time = (current_millis - last_updated_millis) / 1000.0f;
    
    // Protection for dt=0 on first tic
    if(elapsed_time <= 0) elapsed_time = 0.01; 

    computeDerivedGains(elapsed_time);

    // PID Compute
    double output = -a_1/a_0*buffer[2] - a_2/a_0*buffer[3] + b_0/a_0*error + b_1/a_0*buffer[0] + b_2/a_0*buffer[1];

    // Anti-windup / Saturation
    if(output > upper_bound){
        output = upper_bound;
    }
    else if(output < lower_bound){
        output = lower_bound;
    }

    // Buffer update
    buffer[1] = buffer[0]; // e[n-1] = e[n]
    buffer[0] = error;     // e[n] = current error
    
    buffer[3] = buffer[2]; // y[n-1] = y[n]
    buffer[2] = output;    // y[n] = current output

    // Update time
    last_updated_millis = millis();
    return output;
}

void PID::setGains(float kp, float ki, float kd) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
}

void PID::computeDerivedGains(float t_s){
    b_0 = _kp*(n*t_s + 1) + _ki*t_s*(n*t_s + 1) + _kd*n;
    b_1 = -(_kp*(2+n*t_s) + _ki*t_s + 2*_kd*n);
    b_2 = _kp + _kd * n;
    a_0 = (1+ n * t_s);
    a_1 = (1 + n * t_s);
    a_2 = 1.0f; 
}

void PID::setOutputLimits(float min_output, float max_output) {
    upper_bound = max_output;
    lower_bound = min_output;
}