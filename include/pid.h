/** PID.h
* A 2DOF discrete time PID controller class for C++ projects.
* This class implements a PID controller with
* proportional, integral, and derivative gains, along with anti-windup
* output limits.
* The output values are returned by the tick(set_point, feedback) method,
* which performs the PID calculation based on the current feedback passed by value
* and computed derived PID gains.
* 
* The PID algorithm is based on the calculated Laplace Transform of a continuous PID controller,
* converted to a discrete time implementation using the backward Euler method.
*
* These information along the equations used can be found in the following reference:
* https://www.scilab.org/discrete-time-pid-controller-implementation.
*/

#ifndef PID_H

#define PID_H

#include <Arduino.h>

struct Param {
    /** A struct to hold the PID parameters
    *Args :
    *    - `kp` : Proportional gain
    *    - `ki` : Integral gain
    *    - `kd` : Derivative gain
    *    - `n` : Derivative term filter coefficient
    *    - `min_output` : Minimum output value (anti-windup)
    *    - `max_output` : Maximum output value (anti-windup)
    */
    float kp;
    float ki;
    float kd;
    int n;
    float min_output;
    float max_output;
};

class PID {
    public :
        /**
        *\brief PID Controller Class
        *This class implements a 2DOF PID controller for use in control systems.
        *Args :
        *    - `param` : A Param struct containing the PID parameters        
        */
        PID(const Param &_param);
        /** Set the PID gains
         * Args :
         *    - `kp` : Proportional gain
         *    - `ki` : Integral gain
         *    - `kd` : Derivative gain
         */
        void setGains(float kp, float ki, float kd);
        /** Compute the 2DOF discrete time PID derivative gains
         * Args :
         *    - `t_s` : Sampling time in seconds
         */
        void computeDerivedGains(float t_s);
        /** Set output limits for anti-windup
         * Args :
         *    - `min_output` : Minimum output value
         *    - `max_output` : Maximum output value
         */
        void setOutputLimits(float min_output, float max_output);
        /** Compute the control output
         * Args :
         *    - `set_point` : Desired set point
         *    - `feedback` : Current feedback value
         * Returns :
         *    - Control output value (float)
         */
        double tick(double set_point, double feedback);
    private :
        Param param;                    // PID parameters
        float last_updated_millis;      // Last update time in milliseconds
        int n;                          // Derivative term filter coefficient
        double _kp;                     // Proportional gain
        double _ki;                     // Integral gain
        double _kd;                     // Derivative gain
        double b_0, b_1, b_2;           // Derived numerator coefficients
        double a_0, a_1, a_2;           // Derived denominator coefficients
        double buffer[4];               // Buffer to store previous errors and outputs
        double t_s;                     // Sampling time
        double upper_bound;             // Maximum output value
        double lower_bound;             // Minimum output value
};

#endif // PID_H