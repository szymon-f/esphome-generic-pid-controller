# Generic PID controller for ESPHome
This repository contains an implementation of a generic PID controller component for ESPHome.

# Usage
To use it, simply copy the `GenericPIDController` folder over to your project as an external component. The component name for use in config is `GenericPIDController`.

# Parameters
Mandatory parameters:

- `id`: id of the component
- `control_parameters`: Object with core PID tuning values.
	- `kp`: Proportional gain
	- `ki`: Integral gain
	- `kd`: Derivative gain
	- `default_setpoint`: Typical setpoint value
    - `input_sensor`: Reference to a `sensor.Sensor` component providing the process variable input
- `output_actuator`: Reference to an `output.FloatOutput` component the controller drives

Optional parameters:
- `control_parameters.feedforward_value`: Feedforward term added to controller output. Default is `0.0`
- `update_interval`: How often the component should refresh. Default is `"1s"`
- `external_setpoint`: Reference to a `number.Number` providing an external dynamic setpoint
- `external_K_p`, `external_K_i`, `external_K_d`: References to `number.Number` entities allowing external tuning of `kp`, `ki`, `kd`
- `external_on_off_switch`: Reference to a `switch.Switch` to externally enable/disable the controller
- `enabled_by_default`: Whether the controller starts enabled. Default is `True`
- `relay_autotuning`: Object enabling relay autotuning
	- `enabled`: Boolean flag to enable relay autotuning. Cannot be set to `True` if `cohen_coon_autotuning` is enabled
	- `setpoint_crossing_count`: Number of setpoint crossings to observe. Default is `5`
	- `low_power_multiplier`: Low relay output multiplier used during autotuning. Range: `0.0`–`1.0`. Default: `0.3`. If `high_power_multiplier` is not set, must be < `0.6`
	- `high_power_multiplier`: High relay output multiplier used during autotuning. Range: `0.0`–`1.0`. Default: `0.6`. If `low_power_multiplier` is not set, must be > `0.3`. If both set, must be > `low_power_multiplier`
- `cohen_coon_autotuning`: Object enabling Cohen–Coon autotuning
	- `enabled`: Boolean flag to enable Cohen–Coon autotuning
	- `setpoint_epsilon`: Treshold for determining whether two consecutive samples are "the same", and therefore the process has stabilized. Must be > 0. Default: `0.1`
	- `step_change`: Fractional step size to apply during tuning. Must be > 0 and <= 1 (ideally 0.2–0.8). Default: `0.3`.
	- `max_samples`: Maximum number of samples to collect during autotuning. Must be > 0. Default: `10000`.

# Additional stuff
An example config is provided (`fopdt.yaml`), with a First Order Plus Dead Time simulation of a room with a heater. To use it, you need to create a `secrets.yaml` file in the same directory as the example config and define `wifi_ssid` as well as `wifi_password`.

`fopdt_simulation.yaml` is the config file used for creating this simulation graph (`relay_vs_cohencoon_fopdt.png`).
