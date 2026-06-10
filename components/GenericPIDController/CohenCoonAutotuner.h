#pragma once
#include "PIDComponent.h"
#include <vector>

namespace esphome::GenericPIDController {

const char * const CCTAG = "genericPID.CohenCoonAutotuner";

class CohenCoonAutotuner {
public:
    CohenCoonAutotuner() = delete;
    CohenCoonAutotuner(CohenCoonAutotuner &other) = delete;
    CohenCoonAutotuner(CohenCoonAutotuner &&other) = delete;

    /**
     * (the only) Constructor for the CohenCoonAutotuner class.
     *
     * @param parent Raw pointer to the parent PIDComponent.
     * @param initial_setpoint The initial MV value when autotuning is started.
     * @param setpoint_epsilon The epsilon value for determining steady state. If two consecutive readings are within this range, the process is assumed to be in steady state.
     * @param step_change_multiplier The multiplier for the step change. Should be in range 0.2 - 0.8 for most accurate autotuning.
     * @param max_iterations The maximum number of iterations to run autotuning for.
     */
    CohenCoonAutotuner(PIDComponent *parent, float initial_setpoint, float setpoint_epsilon, float step_change_multiplier, int max_iterations) :
    parent_(parent), setpoint_epsilon_(setpoint_epsilon), step_change_multiplier_(step_change_multiplier), initial_MV_(initial_setpoint), max_iter_(max_iterations) {
        // there will be at least 100 samples taken
        this->recorded_values_.reserve(100);
        this->recorded_timestamps_.reserve(100);

        this->first_sample_time_ = millis();
    }

    /** 
        Call this method the same way, as you would call update() on PIDController.

        This method cleans up after itself - when autotuning is done, it sets the calculated gains in the controller and switches it to normal mode.
    */
    void update();

protected:
    PIDComponent *parent_;

    /**
     * Sets up autotuning
     */
    void startAutotuning();

    /**
     *  Calculates the parameters and cleans up autotuning.
     */
    void endAutotuning();

    /**
     * Sets the output actuator to the given value.
     * @param value The value to set the output actuator to.
     */
    void setOutput(float value) {
        this->parent_->output_->set_level(value);
    }

    // used to call startAutotuning only once
    bool should_setup_ = true;

    // if difference of PV from two consecutive samples is smaller than this, the process is assumed to be in steady state
    float setpoint_epsilon_ = 1e-1; 

    // how big step change should be introduced (as a multiplier of the difference between max and min output)
    float step_change_multiplier_ = 0.3;

    // PV value before step change is introduced.
    float initial_PV_ = 0.0;

    // value of MV when autotuning is started. Essential for correctly calculating parameters.
    float initial_MV_; 

    // output after step change
    float new_setpoint_ = 0.0;

    // timestamp (in ms) of the first sample taken
    uint32_t first_sample_time_; 

    // how many samples were taken
    size_t num_iter_ = 0;

    // Maximum number of iterations to run autotuning for
    size_t max_iter_ = 10000;

    /*
     * Recorded PV values and their timestamps.
     */
    std::vector<float> recorded_values_;
    std::vector<uint32_t> recorded_timestamps_;

    /* 
     * Calculated output parameters
     */
    float K_p_ = 0.0;
    float K_i_ = 0.0;
    float K_d_ = 0.0;

}; // class CohenCoonAutotuner

} // namespace esphome::GenericPIDController
