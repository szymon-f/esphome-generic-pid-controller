#include "CohenCoonAutotuner.h"
#include "PIDController.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cstdint>
#include <numeric>

namespace esphome::GenericPIDController {

void CohenCoonAutotuner::startAutotuning() {
    this->parent_->setControllerMode(PID_MODE::COHEN_COON_TUNING);
    this->initial_PV_ = this->parent_->getProcessVariable();

    /*
        Introduce a step change in process variable
    */
    const float u_min = this->parent_->getUmin();
    const float u_max = this->parent_->getUmax();
    this->new_setpoint_ = this->initial_MV_ + (u_max - u_min) * this->step_change_multiplier_;

    if (this->initial_MV_ >= (u_max - u_min) * (1 - this->step_change_multiplier_)) {
        ESP_LOGE(CCTAG, "Autotuning failed. Initial setpoint (%f) is too close to the upper bound (%f).", this->initial_MV_, u_max);
        this->parent_->handleAutotuningFailure();
        return;
    }

    ESP_LOGD(CCTAG, "Introducing step change to setpoint: %f", this->new_setpoint_);
    this->setOutput(this->new_setpoint_);
}

void CohenCoonAutotuner::update() {
    // if update is run for the first time, call the preparation method
    if (this->should_setup_) {
        this->should_setup_ = false;
        this->startAutotuning();
    }

    // too many iterations => cannot autotune
    if (this->num_iter_ >= this->max_iter_) {
        ESP_LOGE(CCTAG, "Maximum number of iterations (%zu) reached. Autotuning failed.", this->max_iter_);
        this->parent_->handleAutotuningFailure();
        return;
    }

    /*
        Record timestamps of PV
    */
    float process_variable = this->parent_->getProcessVariable();
    // do at least 100 time steps before checking if the temperature has stabilized
    if (this->num_iter_ > 100) {
        // difference between two consecutive readings is smaller than the epsilon => process has stabilized
        if (std::abs(process_variable - this->recorded_values_.back()) < this->setpoint_epsilon_) {
            this->endAutotuning();
            return;
        }
    }

    ESP_LOGD(CCTAG, "Iteration: %zu\tlast PV: %f", this->num_iter_, this->recorded_values_.back());

    const uint32_t now = millis(); 
    this->recorded_values_.push_back(process_variable);
    this->recorded_timestamps_.push_back(now);
    this->num_iter_++;
}

/*
    Cohen-Coon tuning. This method results in coefficients that may overshoot the target, but will get the PV to the setpoint as quickly as possible.
    The process looks like this:
        1. Make sure that the process is in a steady state
        2. introduce a step change in the manipulated variable
        3. wait until the process settles at a new steady state
    
    Using the data collected during the step change, the following values are calculated:
        - [t0] The moment (timestamp) when the change in manipulated variable was introduced
        - [A] How big the step change was
        - [B] How big was the difference in manipulated variable (between initial and new steady state)
        - [t2] How long it took for the PV to reach 50% of the change between initial and new steady state
        - [t3] How long it took for the  PV to reach 63.2% of the change between initial and new steady state
*/
void CohenCoonAutotuner::endAutotuning() {
    // average the last few samples to minimize effects of noise
    constexpr size_t num_samples_to_average = 5;
    const float averaged_final_PV = std::accumulate(
        this->recorded_values_.end() - num_samples_to_average, // don't have to check if it's in range, since there will always be at least  100 samples
        this->recorded_values_.end(),
        0.0f
    ) / (float) num_samples_to_average;

    // difference between initial temperature and the one after step change
    const float deltaPV = averaged_final_PV - this->initial_PV_;

    /*
        find the timepoint when PV crosses the halfway point of change
    */
    const float target_half = this->initial_PV_ + deltaPV / 2;
    auto it_t_2 = std::find_if(
        this->recorded_values_.begin(),
        this->recorded_values_.end(), 
        [target_half](float value) { return value >= target_half; }
    );
    if (it_t_2 == this->recorded_values_.end()) {
        ESP_LOGE(CCTAG, "Couldn't find the midpoint. Autotuning failed. First value observed: %f, "
            "Last value observed: %f", this->recorded_values_.front(), this->recorded_values_.back());
        this->parent_->handleAutotuningFailure();
        return;
    }
    // index of the first time the 0.5 point was reached
    auto t_2_idx = it_t_2 - this->recorded_values_.begin();
    // how much relative time (in seconds) it took to reach the halfway point
    const float t_2 = (this->recorded_timestamps_[t_2_idx] - this->first_sample_time_) / 1000.0;

    /*
        find the timepoint when PV crosses 0.632 point of change
    */
    const float target_632 = this->initial_PV_ + deltaPV * 0.632;
    auto it_t_3 = std::find_if(
        this->recorded_values_.begin(),
        this->recorded_values_.end(),
        [target_632](float value) { return value >= target_632; }
    );
    if (it_t_3 == this->recorded_values_.end()) {
        ESP_LOGE(CCTAG, "Couldn't find the 0.632 point. Autotuning failed. First value observed: %f, "
            "Last value observed: %f", this->recorded_values_.front(), this->recorded_values_.back());
        this->parent_->handleAutotuningFailure();
        return;
    }
    // index of the first time the 0.632 point was reached
    auto t_3_idx = it_t_3 - this->recorded_values_.begin();
    // how much relative time (in seconds) it took to reach the 0.632 point
    const float t_3 = (this->recorded_timestamps_[t_3_idx] - this->first_sample_time_) / 1000.0;

    // relative timestamp, at which the input change occured (in seconds)
    const float t_0 = 0.0;

    if (std::abs(t_2 - t_3) < 1e-6) {
        ESP_LOGE(CCTAG, "t2 (time when 50% of change is reached) and t3 (time when 63.2% of change is reached) are equal. Cannot calculate coefficients. "
            "First value observed: %f, Last value observed: %f", this->recorded_values_.front(), this->recorded_values_.back());
        this->parent_->handleAutotuningFailure();
        return;
    }

    // If process doesn't respond in a monotonic way to step change, the calculations break.
    if (t_3 - t_2 < 0.0) {
        ESP_LOGE(CCTAG, "Final value is smaller than the value at halfway point. This autotuning method assumes a FOPDT model, "
            "which breaks down in higher order processes.");
        this->parent_->handleAutotuningFailure();
        return;
    }

    // calculate coefficients
    const float t_1 = (t_2 - std::log(2.0) * t_3) / (1 - std::log(2.0));
    const float tau = t_3 - t_1;
    const float tau_del = t_1 - t_0;
    const float K = deltaPV / (this->new_setpoint_ - this->initial_MV_);
    const float r = tau_del / tau;

    const float K_c = 1 / (r * K) * (4.0/3.0 + r/4);
    const float tau_int = tau_del * (32 + 6*r) / (13 + 8*r);
    const float tau_der = tau_del * 4 / (11 + 2*r);

    /* cohen-coon rules for PID
     * K_c = 1/rK * (4/3 + r/4)
     * tau_int = tau_del * (32 + 6r)/(13+8r)
     * tau_der = tau_del * 4/(11 + 2r)
     */
    this->K_p_ = K_c;
    this->K_i_ = this->K_p_ / tau_int;
    this->K_d_ = this->K_p_ * tau_der;

    // set parameters
    this->parent_->setKp(this->K_p_);
    this->parent_->setKi(this->K_i_);
    this->parent_->setKd(this->K_d_);

    ESP_LOGI(CCTAG, "Cohen-Coon autotuning finished.\nCalculated parameters: K_p: %.4f, K_i: %.4f, K_d: %.4f", this->K_p_, this->K_i_, this->K_d_);

    // set controller mode back to normal
    this->parent_->setControllerMode(PID_MODE::NORMAL);
}

} // namespace esphome::GenericPIDController
