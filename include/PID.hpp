#pragma once
#include "pros/rtos.hpp"
#include <algorithm>
#include <cstddef>
class PID{
    public:
    float kp;
    float ki;
    float kd;

    PID(float ki, float kd, float kp){
        this->ki = ki;
        this->kd = kd;
        this->kp = kp;
    }
    
    //calculates the PID
    float calculatePID(float target, float current){
        current_time = pros::millis();
        dt = (current_time - prev_time) / 1000.0f;
        prev_time = current_time;        
        float error = target-current;
        if(prev_error != -999999){
            derivative = (error-prev_error) *(dt);
        } else{
            derivative=0;
        }
        prev_error = error;

        //prevents integral windup
        if(std::abs(integral) < maxIntegral){
            integral += error/dt;
        }

        float output = kp*error + derivative*kd+integral*ki;

        return std::clamp(output, -600.0f,600.0f);

    };
    
    //resets the integral
    void resetIntegral(){
        integral=0;
    }


    void tunePID(float ki, float kd, float kp){
        this->ki = ki;
        this->kd = kd;
        this->kp = kp;
    }

    private:
    float dt=0;
    float prev_time = 0;
    float current_time=0;
    float integral=0;
    float derivative=0;
    float maxIntegral=99;
    float prev_error=-999999;

};