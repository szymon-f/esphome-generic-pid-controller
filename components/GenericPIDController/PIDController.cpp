#include "PIDController.h"
#include "esphome/core/log.h"
#include <algorithm>

float esphome::GenericPIDController::PIDController::update(float process_value, float setpoint, float feedforward) {
    
    if (this->operation_mode_ != PID_MODE::NORMAL) {
        return feedforward;
    }    

    // calculate error
    float error = setpoint - process_value;

    // calculate proportional
    float proportional = error;

    // calculate derivative
    float derivative = 0.0;
    if (num_samples_ > 0) {
        derivative = (error - this->prev_error_) / this->dt_;
    }

    // calculate temporary output (with old integral value)
    float tmp_out = 
        this->K_p_ * proportional
        + this->K_i_ * this->integral_
        + this->K_d_ * derivative
        + feedforward;

    // clamp temporary output
    float tmp_out_clamped = std::clamp(tmp_out, this->u_min_, this->u_max_);

    /*
        Only integrate if it helps the controller.

        - Output is at upper limit and error>0 (integral will grow) => integrating current error will only add to windup => don't integrate
        - Output is at lower limit and error<0 (integral will get smaller) 
          => integrating current error will make windup worse (in negative direction)
          => don't integrate
        - Output is somewhere inside limits => integrating will help => integrate
        - Output is at upper limit and error<0 (integral will get smaller) => integrating will diminish the windup => integrate
        - Output is at lower limit and error>0 (integral will grow) => integrating will make the controller go to setpoint quicker => integrate
    
        So only integrate if (not (output at max and error>0) and not (output at min and error<0))
    */
    if (!(tmp_out_clamped >= this->u_max_ && error > 0) && // not (output at max and integral will grow)
        !(tmp_out_clamped <= this->u_min_ && error < 0))   // not (output at min and integral will get smaller)
    {
        this->integral_ += this->dt_ * error;
    }
    ESP_LOGD("GenericPID.PIDController", "Proportional: %.2f, Integral: %.2f, Derivative: %.2f", this->K_p_ * proportional, this->K_i_ * this->integral_, this->K_d_ * derivative);

    // recalculate the output with the (possibly) updated integral value
    float output = 
        std::clamp(
            this->K_p_ * proportional + this->K_i_ * this->integral_ + this->K_d_ * derivative + feedforward,
            this->u_min_,
            this->u_max_);

    ESP_LOGD("GenericPID.PIDController", "Output after clamping: %.2f", output);

    // update state variables (integral updated during calculations above)
    this->prev_error_ = error;
    this->prev_input_ = process_value;
    this->num_samples_++;

    return output;
}