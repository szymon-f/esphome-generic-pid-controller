#pragma once

#include "esphome/components/output/float_output.h"
#include "esphome/components/number/number.h"
#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "PIDController.h"
#include <cstdint>

namespace esphome::GenericPIDController {

const char * const TAG = "genericPID.pollingComponent";

class RelayAutotuner;
class CohenCoonAutotuner;

class PIDComponent : public PollingComponent {
    friend class RelayAutotuner;
    friend class CohenCoonAutotuner;
public:
    PIDComponent() = default;

    ~PIDComponent();

    /**
     * @param update_interval The update interval in ms
     */
    PIDComponent(uint32_t update_interval): PollingComponent(update_interval) {
        this->update_interval_ = update_interval;
    }

    void setup() override;
    void update() override;
    void dump_config() override;

    float getKp() const { return controller_.getKp(); }
    void setKp(float K_p) { controller_.setKp(K_p); }

    float getKi() const { return controller_.getKi(); }
    void setKi(float K_i) { controller_.setKi(K_i); }

    float getKd() const { return controller_.getKd(); }
    void setKd(float K_d) { controller_.setKd(K_d); }

    // dt in seconds
    float getDt() const { return controller_.getDt(); }
    void setDt(float dt) { controller_.setDt(dt); }

    // dt in milliseconds
    void setDtFromMilliseconds(uint32_t dt_ms) { controller_.setDt(dt_ms / 1000.0f); }

    float getIntegral() const { return controller_.getIntegral(); }

    float getUmin() const { return controller_.getUmin(); }
    void setUmin(float u_min) { this->controller_.setUmin(u_min); }

    float getUmax() const { return controller_.getUmax(); }
    void setUmax(float u_max) { this->controller_.setUmax(u_max); }

    float getProcessVariable() const { return this->process_variable_; }

    void setFeedforward(float feedforward) { this->feedforward_ = feedforward; }
    float getFeedforward() const { return this->feedforward_; }

    PID_MODE getControllerMode() const { return this->controller_.getMode(); }
    void setControllerMode(PID_MODE mode) { this->controller_.setMode(mode); }

    uint32_t getUpdateInterval() const { return this->update_interval_; }
    void setUpdateInterval(uint32_t update_interval) { this->update_interval_ = update_interval; }

    void setInputSensor(sensor::Sensor* sensor) { this->input_sensor_ = sensor; }

    void setOutput(output::FloatOutput* output) { this->output_ = output; }

    void setSetpoint(float setpoint) { this->setpoint_ = setpoint; }
    float getSetpoint() const { return this->setpoint_; }

    void setExternalSetpoint(number::Number* setpoint) { this->external_setpoint_ = setpoint; }

    /*
        Relay autotuning setters 
    */
    void setShouldRelayAutotune(bool should_relay_autotune) { this->should_relay_autotune_ = should_relay_autotune; }
    void setRelayAutotuningLowMult(float low_mult) { this->relay_low_mult_ = low_mult; }
    void setRelayAutotuningHighMult(float high_mult) { this->relay_high_mult_ = high_mult; }
    void setRelayAutotuningMaxSetpointCrossingCnt(int max_setpoint_crossing_cnt) { this->relay_autotuning_max_setpoint_crossing_cnt_ = max_setpoint_crossing_cnt; }

    /*
        Cohen-Coon autotuning setters
    */
    void setShouldCohenCoonAutotune(bool should_cohen_coon_autotune) { this->should_cohen_coon_autotune_ = should_cohen_coon_autotune; }
    void setCohenCoonSetpointEpsilon(float setpoint_epsilon) { this->cohen_coon_setpoint_epsilon_ = setpoint_epsilon; }
    void setCohenCoonStepChangeMultiplier(float step_change_multiplier) { this->cohen_coon_step_change_multiplier_ = step_change_multiplier; }
    void setCohenCoonMaxSamples(int max_samples) { this->cohen_coon_max_samples_ = max_samples; }

    /*
        Optional external components setters
    */
    void setExternalKp(number::Number *K_p) { this->external_K_p_ = K_p; }
    void setExternalKi(number::Number *K_i) { this->external_K_i_ = K_i; }
    void setExternalKd(number::Number *K_d) { this->external_K_d_ = K_d; }
    void setExternalOnOffSwitch(switch_::Switch *on_off_toggle) { this->on_off_toggle_ = on_off_toggle; }

    void setEnabled(bool enabled) { this->enabled_ = enabled; }

protected:
    PIDController controller_{1.0, 0.0, 0.0, 0.0, 1.0, 1};

    /* ========== dt calculation ========== */

    // returns the number of milliseconds since the last call to this function.
    float get_actual_dt();
    // number of milisseconds between get_actual_dt calls.
    uint32_t last_call_time_ = 0;

    /* ======= end dt calculation ========== */

    void handleAutotuningFailure();

    /* ===== relay autotuning ====== */

    RelayAutotuner *relay_autotuner_{nullptr};
    void start_relay_autotuning();
    int relay_autotuning_max_setpoint_crossing_cnt_ = 20; // how many times the setpoint should be crossed during relay autotuning before we decide that we have enough data
    float relay_high_mult_ = 0.6; // multiplier for setting the high power level
    float relay_low_mult_ = 0.3; // multiplier for setting the low power
    bool should_relay_autotune_ = false; // flag from config

    /* ===== end relay autotuning ====== */


    /* ===== Cohen-Coon autotuning ====== */

    CohenCoonAutotuner *cohen_coon_autotuner_{nullptr};
    void start_cohen_coon_autotuning();
    bool should_cohen_coon_autotune_ = false; // flag from config
    float cohen_coon_setpoint_epsilon_ = 1e-1; // epsilon for Cohen-Coon autotuning
    float cohen_coon_step_change_multiplier_ = 0.3; // multiplier for the step change
    int cohen_coon_max_samples_ = 10000; // maximum number of samples for Cohen-Coon autotuning

    /* ==== end Cohen-Coon autotuning ==== */

    // update interval in ms
    uint32_t update_interval_ = 1;

    float setpoint_ = 0;

    float feedforward_ = 0;

    float process_variable_ = 0.0;

    sensor::Sensor *input_sensor_{nullptr};
    output::FloatOutput *output_{nullptr};

    number::Number *external_setpoint_{nullptr};
    number::Number *external_K_p_{nullptr};
    number::Number *external_K_i_{nullptr};
    number::Number *external_K_d_{nullptr};

    switch_::Switch *on_off_toggle_{nullptr};

    bool enabled_ = true;

}; // class PIDComponent

} // namespace esphome::GenericPIDController