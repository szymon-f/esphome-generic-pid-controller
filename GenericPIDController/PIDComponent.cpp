#include "PIDComponent.h"
#include "PIDController.h"
#include "RelayAutotuner.h"
#include "CohenCoonAutotuner.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome::GenericPIDController {

PIDComponent::~PIDComponent() {
    if (this->relay_autotuner_ != nullptr) {
        delete this->relay_autotuner_;
        this->relay_autotuner_ = nullptr;
    }
    if (this->cohen_coon_autotuner_ != nullptr) {
        delete this->cohen_coon_autotuner_;
        this->cohen_coon_autotuner_ = nullptr;
    }
}

void PIDComponent::start_relay_autotuning() {
    ESP_LOGI(TAG, "Starting relay autotuning. This can take a while.");
    this->relay_autotuner_ = new RelayAutotuner(
        this,
        this->controller_.getUmin(),
        this->controller_.getUmax(),
        this->setpoint_,
        this->relay_autotuning_max_setpoint_crossing_cnt_,
        this->update_interval_,
        this->relay_low_mult_,
        this->relay_high_mult_
    );

    this->controller_.setMode(GenericPIDController::PID_MODE::RELAY_TUNING);
}

void PIDComponent::start_cohen_coon_autotuning() {
    ESP_LOGI(TAG, "Starting Cohen-Coon autotuning. This can take a while.");
    this->cohen_coon_autotuner_ = new CohenCoonAutotuner(
        this,
        this->getUmin(),
        this->cohen_coon_setpoint_epsilon_,
        this->cohen_coon_step_change_multiplier_,
        this->cohen_coon_max_samples_
    );

    this->controller_.setMode(GenericPIDController::PID_MODE::COHEN_COON_TUNING);
}

void PIDComponent::setup() {
    ESP_LOGD(TAG, "Setting up PID Controller");

    if (this->input_sensor_ == nullptr) {
        ESP_LOGE(TAG, "Input sensor not set!");
        return;
    }
    if (this->output_ == nullptr) {
        ESP_LOGE(TAG, "Output actuator not set!");
        return;
    }
    
    // check if u_min and u_max match the output limits
    if (this->output_->get_min_power() > this->controller_.getUmin() || this->output_->get_max_power() < this->controller_.getUmax()) {
        ESP_LOGW(TAG, "Controller output limits (u_min: %.2f, u_max: %.2f) do not match output actuator limits (min: %.2f, max: %.2f)! This may cause issues.",
            this->controller_.getUmin(), this->controller_.getUmax(),
            this->output_->get_min_power(), this->output_->get_max_power()
        );
    }

    // Force controller to always get the most recent value from  the sensor
    if (this->input_sensor_ != nullptr) {
        this->input_sensor_->add_on_state_callback([this](float new_value) {
            this->process_variable_ = new_value;
            ESP_LOGD(TAG, "Process variable updated by input sensor to: %.2f", new_value);
        });
    }

    // callback for external setpoint changes
    if (this->external_setpoint_ != nullptr) {
        this->external_setpoint_->add_on_state_callback([this](float new_value) {
            this->setSetpoint(new_value);
            ESP_LOGD(TAG, "Setpoint updated by external component to: %.2f", new_value);
        });
    }

    // callback for external K_p changes
    if (this->external_K_p_ != nullptr) {
        this->external_K_p_->add_on_state_callback([this](float new_value) {
            this->controller_.setKp(new_value);
            ESP_LOGD(TAG, "K_p updated by external component to: %.4f", new_value);
        });
    }
    // callback for external K_i changes
    if (this->external_K_i_ != nullptr) {
        this->external_K_i_->add_on_state_callback([this](float new_value) {
            this->controller_.setKi(new_value);
            ESP_LOGD(TAG, "K_i updated by external component to: %.4f", new_value);
        });
    }
    // callback for external K_d changes
    if (this->external_K_d_ != nullptr) {
        this->external_K_d_->add_on_state_callback([this](float new_value) {
            this->controller_.setKd(new_value);
            ESP_LOGD(TAG, "K_d updated by external component to: %.4f", new_value);
        });
    }

    // callback for on/off toggle changes
    if (this->on_off_toggle_ != nullptr) {
        this->on_off_toggle_->add_on_state_callback([this](bool new_value) {
            this->setEnabled(new_value);
            ESP_LOGD(TAG, "Controller %s by external toggle.", new_value ? "enabled" : "disabled");
        });
    }
}

void PIDComponent::update() {
    if (!this->enabled_) {
        ESP_LOGD(TAG, "Controller is disabled. Skipping update.");
        this->output_->set_level(this->getUmin());
        return;
    }

    if (this->should_relay_autotune_) {
        this->should_relay_autotune_ = false;
        this->start_relay_autotuning();
    }

    if (this->should_cohen_coon_autotune_) {
        this->should_cohen_coon_autotune_ = false;
        this->start_cohen_coon_autotuning();
    }

    float process_variable = this->getProcessVariable();

    /*
        Guard against invalid input.

        NaN can arise when this method was called, but the sensor hasn't been updated for the first time yet.
    */
    if (std::isnan(process_variable)) {
        ESP_LOGE(TAG, "Process variable is NaN. No update on controller performed");
        return;
    }
    if (std::isinf(process_variable)) {
        ESP_LOGE(TAG, "Process variable is infinite. No update on controller performed");
        return;
    }

    float setpoint = this->setpoint_;
    float dt = this->get_actual_dt();
    PID_MODE current_mode = this->controller_.getMode();

    if (current_mode == PID_MODE::RELAY_TUNING) {
        ESP_LOGD(TAG, "Relay autotuning in progress...");
        this->relay_autotuner_->update();
        return;
    } else if (current_mode == PID_MODE::COHEN_COON_TUNING) {
        ESP_LOGD(TAG, "Cohen-Coon autotuning in progress...");
        this->cohen_coon_autotuner_->update();
        return;
    } else {
        // update controller
        this->controller_.setDt(dt);
        float controller_output = this->controller_.update(process_variable, setpoint, this->feedforward_);

        // set output
        this->output_->set_level(controller_output);
        ESP_LOGD(TAG, "Process variable: %.2f, Setpoint: %.2f, Controller output: %.2f, "
            "Feedforward: %.2f", process_variable, setpoint, controller_output, this->feedforward_);
        return;
    }
}

void PIDComponent::dump_config() {
    ESP_LOGCONFIG(TAG,
        "Generic PID Controller:\n"
        "  K_p: %.4f\n"
        "  K_i: %.4f\n"
        "  K_d: %.4f\n"
        "  feedforward: %.4f\n"
        "  update_interval: %dms\n",
        this->getKp(),
        this->getKi(),
        this->getKd(),
        this->getFeedforward(),
        this->update_interval_
    );
}
/** 
 * @brief Returns the actual time step in seconds
 * @return The time step in seconds
 */
float  PIDComponent::get_actual_dt() {
    uint32_t now = millis();
    if (this->last_call_time_ == 0) {
        this->last_call_time_ = now;
        return 0.0;
    }
    float dt = (now - this->last_call_time_) / 1000.0f; // convert to seconds
    this->last_call_time_ = now;
    return dt;
}

void PIDComponent::handleAutotuningFailure() {
    ESP_LOGE(TAG, "Autotuning failed. Please check the logs for more details.");
    ESP_LOGE(TAG, "Reverting to default PID parameters and switching to normal mode.");
    // set some safe default parameters
    this->controller_.setKp(0.5);
    this->controller_.setKi(0.05);
    this->controller_.setKd(0.0);
    this->controller_.setMode(GenericPIDController::PID_MODE::NORMAL);
}

} // namespace esphome::GenericPIDController
