#pragma once

#include <cstdint>

namespace esphome {
namespace GenericPIDController {

/**
 * Enum representing the mode of the PID controller.
 * Used to distinguish between normal operation and different autotuning modes.
 */
enum class PID_MODE: uint8_t {
    RELAY_TUNING,
    COHEN_COON_TUNING,
    NORMAL
};

class PIDController {
public:
    PIDController() = delete;
    PIDController(PIDController &other) = delete;
    PIDController(PIDController &&other) = delete;

    /**
     * Constructor with all parameters
     *
     * @param K_p proportional gain
     * @param K_i integral gain 
     * @param K_d derivative gain
     * @param u_min minimal output value of the controller
     * @param u_max maximal output value of the controller
     */
    PIDController(float K_p, float K_i, float K_d, float u_min, float u_max, float dt)
        : K_p_(K_p), K_i_(K_i), K_d_(K_d), u_min_(u_min), u_max_(u_max), dt_(dt) {}

    /**
     * Main controller loop. This function is meant to be called every dt seconds
     * @param process_value value of the process (Process Variable)
     * @param setpoint the desired value of the process
     * @param feedforward Optional feedforward value that bypasses the error calculation and is added as-is to the output. Default value is 0
     * @return output to be used in changing the process variable
     */
    float update(float process_value, float setpoint, float feedforward=0);

    // getters and setters
    float getKp() const { return K_p_; }
    void setKp(float K_p) { this->K_p_ = K_p; }

    float getKi() const { return K_i_; }
    void setKi(float K_i) { this->K_i_ = K_i; }

    float getKd() const { return K_d_; }
    void setKd(float K_d) { this->K_d_ = K_d; }

    float getDt() const { return dt_; }
    void setDt(float dt) { this->dt_ = dt; }

    float getIntegral() const { return integral_; }

    float getUmin() const { return u_min_; }
    void setUmin(float u_min) { this->u_min_ = u_min; }

    float getUmax() const { return u_max_; }
    void setUmax(float u_max) { this->u_max_ = u_max; }

    void setMode(PID_MODE mode) { this->operation_mode_ = mode; }
    PID_MODE getMode() const { return this->operation_mode_; }

protected:

    /* 
        PID multipliers
    */
    float K_p_ = 0;
    float K_i_ = 0;
    float K_d_ = 0;

    /*
        Output limits
    */
    float u_min_;
    float u_max_;

    /*
        Internal state
    */
    float integral_ = 0.0;
    float dt_ = 1.0;
    PID_MODE operation_mode_ = PID_MODE::NORMAL;

    /*
        Previous values
    */
    float prev_error_ = 0.0;
    float prev_input_ = 0.0;
    int num_samples_ = 0;
};


} // namespace GenericPIDController
} // namespace esphome
