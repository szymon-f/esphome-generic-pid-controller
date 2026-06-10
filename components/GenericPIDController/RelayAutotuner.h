#pragma once

#include "PIDComponent.h"
#include "esphome/core/log.h"

namespace esphome::GenericPIDController {

const char * const RATAG = "genericPID.RelayAutotuner";

/*
    Autotuning cannot be done in  the setup() function of PIDComponent, because it's blocking and takes a long time. Additionally, watchdog timer would kick in resetting the microcontroller.
    Instead, relay autotuning is abstracted away into this class
*/
class RelayAutotuner {
public:
    RelayAutotuner() = delete;
    RelayAutotuner(RelayAutotuner &other) = delete;
    RelayAutotuner(RelayAutotuner &&other) = delete;

    /**
     * (the only) Constructor for the RelayAutotuner class.
     * 
     * @param parent The PIDComponent instance that this autotuner will be tuning.
     * @param u_min The minimum output value of the controller
     * @param u_max The maximum output value of the controller
     * @param typical_setpoint A typical setpoint for the process being controlled.
     * @param max_osc_cnt The maximum number of oscillations to include in the tuning. Increasing this number results in better final coefficients, but longer tuning time.
     * @param low_mult A number in range [0, 1]. Controls what the low state MV should be set to during autotuning. Default value is 0.3
     * @param high_mult A number in range [0, 1]. Controls what the high state MV should be set to during autotuning. Default value is 0.6
     * @param dt The time step for the tuning.
     */
    RelayAutotuner(PIDComponent *parent, float u_min, float u_max, float typical_setpoint, int max_setpoint_crossing_cnt, float dt, float low_mult, float high_mult)
        : parent_(parent), u_min_(u_min), u_max_(u_max), typical_setpoint_(typical_setpoint), 
          max_setpoint_crossing_cnt_(max_setpoint_crossing_cnt), dt_(dt), low_mult_(low_mult), high_mult_(high_mult)
        {
            if (low_mult < 0 || low_mult > 1) {
                ESP_LOGE(RATAG, "Constructor parameter 'low_mult' of RelayAutotuner class must be a number between 0 and 1. Value passed: %f",  this->low_mult_);
            }
            if (high_mult < 0 || high_mult > 1) {
                ESP_LOGE(RATAG, "Constructor parameter 'high_mult' of RelayAutotuner class must be a number between 0 and 1. Value passed: %f",  this->high_mult_);
            }
            if (high_mult <= low_mult) {
                ESP_LOGE(RATAG, "Argument high_mult passed in constructor with value of %f was <= low_mult parameter with value of %f.\
                     high_mult must be higher than low_mult", this->high_mult_, this->low_mult_);
            }

            this->relay_low = u_min + (u_max - u_min) * this->low_mult_;
            this->relay_high = u_min + (u_max - u_min) * this->high_mult_;
            this->relay_amplitude = relay_high - relay_low;

            // Hysteresis range is 5 percent of the amplitude between min and max tuning outputs.
            this->hysteresis = (relay_high - relay_low) * 0.05;
        }

    /* 
        Call this method the same way, as you would call update() on PIDController.

        This method cleans up after itself - when autotuning is done, it sets the calculated gains in the controller and switches it to normal mode.
    */
    void update();

    void setHighMult(float newVal) {
        if (newVal < 0 || newVal > 1) {
            ESP_LOGE(RATAG, "setHighMult(): 'high_mult' parameter of RelayAutotuner must be a number between 0 and 1. Value passed: %f",  this->high_mult_);
        }
        this->high_mult_ = newVal;
        this->relay_high = this->u_min_ + (this->u_max_ - this->u_min_) * this->high_mult_;
    }

    void setLowMult(float newVal) {
        if (newVal < 0 || newVal > 1) {
            ESP_LOGE(RATAG, "setLowMult(): 'low_mult' parameter of RelayAutotuner must be a number between 0 and 1. Value passed: %f",  this->low_mult_);
        }
        this->low_mult_ = newVal;
        this->relay_low = this->u_min_ + (this->u_max_ - this->u_min_) * this->low_mult_;
    }

protected:
    PIDComponent *parent_;

    /*
     * input parameters for autotuning
     */
    float u_min_;
    float u_max_;
    float typical_setpoint_;
    int max_setpoint_crossing_cnt_;
    float dt_;
    float low_mult_;
    float high_mult_;

    /*
     * calculated constant parameters
     */
    float relay_low;
    float relay_high;
    float relay_amplitude;
    float hysteresis;

    /*
     * autotuning variables
     */
    int relay_setpoint_crossings = 0;       // number of times the setpoint was crossed
    float relay_min_pv = 1e10;              // minimal process variable seen during relay tuning (per cycle - this value is reset after every cycle found)
    float relay_max_pv = -1e10;             // maximal process variable seen during relay tuning (per cycle - this value is reset after every cycle found)
    float relay_last_pv = 0.0;              // last process variable seen during relay tuning
    float relay_tu_sum = 0.0;               // sum of ultimate periods over a couple of cycles. Ultimate period is the time from one peak to the next peak of the same type (crest or trough)
    float relay_amp_sum = 0.0;              // sum of amplitudes over a couple of cycles
    uint32_t relay_last_crossing_time = 0;  // time of the last crossing (in milliseconds)
};

} // namespace esphome::GenericPIDController
