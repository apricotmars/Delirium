#pragma once
#include "pros/rtos.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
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
        uint32_t current_time = pros::millis();
        float dt = (current_time - prev_time) / 1000.0f;
        float error = target-current;

        //first call, or the first one after a pause (a new move): forget the last move
        if(first_run || dt > maxGap){
            first_run = false;
            integral = 0;
            derivative = 0;
            prev_time = current_time;
            prev_error = error;
        }
        //only update I and D if time has passed, so we never divide by zero
        else if(dt > 0){
            derivative = (error-prev_error) / dt;
            //prevents integral windup
            integral = std::clamp(integral + error*dt, -maxIntegral, maxIntegral);
            prev_time = current_time;
            prev_error = error;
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
    uint32_t prev_time = 0;
    float integral=0;
    float derivative=0;
    float maxIntegral=99;  // in error*seconds
    float prev_error=0;
    bool first_run=true;
    static constexpr float maxGap = 0.1f;  // seconds; call calculatePID more often than this

};