#include "RelayAutotuner.h"
#include "PIDComponent.h"
#include "esphome/core/log.h"
#include <cmath>
#include <cstdlib>

namespace esphome::GenericPIDController {

/*
    Relay autotuning function. The system should be in a steady state prior to autotuning.
    Uses Tyreus-Luyben rules. This results in the controller having slower reaction time than with Cohen-Coon,
    but there is smaller probability of overshooting the setpoint and  oscillations when reaching it.

    Relay autotuning works by introducing controlled oscillations. From them we can get the information on how fast
    and how much a system responds to changes in the input. In the end, the data gathered is turned into PID coefficients.
 */
void RelayAutotuner::update() {
    /*
        After a set amount of crossings happened, calculate gains, set them and
        switch from tuning mode to normal running mode.
    */
    if (relay_setpoint_crossings >= this->max_setpoint_crossing_cnt_) {
        /*
            Calculate gains.

            avg_tu is the average ultimate period (the time from one peak to the next one of the same type)
            avg_amp is the average height of a peak (from the setpoint)
        */
        float avg_tu = relay_tu_sum / this->max_setpoint_crossing_cnt_ / 2;
        float avg_amp = relay_amp_sum / this->max_setpoint_crossing_cnt_;

        // ultimate gain
        float K_u = (4 * this->relay_amplitude) / (M_PI * avg_amp);

        /* 
            Use Tyreus-Luyben rules.

            T_i is integral time. The bigger it is, the 'softer' the integral is
            T_d is derivative time. The bigger it is, the farther into the future the derivative looks.
        */
        float T_i = 2.2 * avg_tu;
        float T_d = avg_tu / 6.3;

        // calculate controller gains
        float K_p = K_u / 2.2;
        float K_i = K_p / T_i;
        float K_d = K_p * T_d;

        ESP_LOGI(RATAG, "Relay autotuning finished.\nCalculated parameters: K_p: %.4f, K_i: %.4f, K_d: %.4f\nSwitching to normal mode.", K_p, K_i, K_d);

        // set controller gains and switch to normal mode.
        this->parent_->controller_.setKp(K_p);
        this->parent_->controller_.setKi(K_i);
        this->parent_->controller_.setKd(K_d);
        this->parent_->controller_.setMode(GenericPIDController::PID_MODE::NORMAL);
        return;
    }   

    ESP_LOGD(RATAG, "setpoint cross cnt: %d", relay_setpoint_crossings);

    /*
        Introduce oscillations.
        If we're below the setpoint => switch the power to high
        If we're above the setpoint => switch the power to low
    */
    const float process_value = parent_->getProcessVariable();
    // Initialize output with a value that won't keep us at a steady state
    float output = parent_->getUmin();
    
    if (process_value < this->typical_setpoint_ - this->hysteresis) {
        output = this->relay_high;
    } else if (process_value > this->typical_setpoint_ + this->hysteresis) {
        output = this->relay_low;
    }

    /*
     * Identify setpoint crossings
     */
    bool crossed_setpoint_from_below = false;
    bool crossed_setpoint_from_above = false;
    if (relay_last_pv < this->typical_setpoint_ && process_value >= this->typical_setpoint_) { crossed_setpoint_from_below = true; }
    if (relay_last_pv > this->typical_setpoint_ && process_value <= this->typical_setpoint_) { crossed_setpoint_from_above = true; }
    // setpoint was crossed => save the values
    if (crossed_setpoint_from_above || crossed_setpoint_from_below) {
        relay_setpoint_crossings++;

        uint32_t now = millis();

        // we don't want to count the initial crossing, since it often doesn't represent the process well
        if (relay_setpoint_crossings > 2) {
            // period of oscillation (in seconds). Count only the high peaks.
            if (crossed_setpoint_from_below) {
                float period = (now - this->relay_last_crossing_time)/ 1000.0f;
                relay_tu_sum += period;
            }

            /*
                Calculate amplitudes (differences between peaks and setpoint).
            */
            float curr_amp = 0.0;
            if (crossed_setpoint_from_above) {
                // previous peak was a crest
                curr_amp = std::abs(this->relay_max_pv - this->typical_setpoint_);
            } else {
                // previous peak was a trough
                curr_amp = std::abs(this->typical_setpoint_ - this->relay_min_pv);
            }
            relay_amp_sum += curr_amp;

            // reset peaks for the next cycle
            this->relay_max_pv = -1e10;
            this->relay_min_pv = 1e10;
        }
        // update this at the end, since we need the previous value earlier
        this->relay_last_crossing_time = now;
    }

    // record peaks
    if (process_value > this->relay_max_pv) { this->relay_max_pv = process_value; }
    if (process_value < this->relay_min_pv) { this->relay_min_pv = process_value; }
    this->relay_last_pv = process_value;

    // set the manipulated variable
    this->parent_->output_->set_level(output);
}

} // namespace esphome::GenericPIDController
