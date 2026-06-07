import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.components import sensor, output, number, switch

pid_ns = cg.esphome_ns.namespace("GenericPIDController")
pid = pid_ns.class_("PIDComponent", cg.PollingComponent)

# control parameters
CONF_CONTROL_PARAMETERS = "control_parameters"
CONF_KP = "kp"
CONF_KI = "ki"
CONF_KD = "kd"
CONF_DEFAULT_SETPOINT = "default_setpoint" # a typical value for the setpoint

# required parameters
CONF_INPUT_SENSOR = "input_sensor"
CONF_FLOAT_OUTPUT = "output_actuator"

# Optional parameters
CONF_FEEDFORWARD_VALUE = "feedforward_value"
CONF_UPDATE_INTERVAL = "update_interval"
CONF_EXTERNAL_SETPOINT = "external_setpoint"
CONF_EXTERNAL_K_P = "external_K_p"
CONF_EXTERNAL_K_I = "external_K_i"
CONF_EXTERNAL_K_D = "external_K_d"
CONF_EXTERNAL_ON_OFF_SWITCH = "external_on_off_switch"
CONF_ENABLED_BY_DEFAULT = "enabled_by_default"

# relay autotuning
CONF_RELAY_AUTOTUNING = "relay_autotuning"
CONF_RELAY_SETPOINT_CROSSING_COUNT = "setpoint_crossing_count"
CONF_RELAY_LOW_MULT = "low_power_multiplier" # multiplier for setting the low power level during relay autotuning. A number in range 0-1
CONF_RELAY_HIGH_MULT = "high_power_multiplier" # multiplier for setting the high power level during relay autotuning. A number in range 0-1
CONF_RELAY_ENABLED = "enabled"

# cohen-coon autotuning
CONF_COHEN_COON_AUTOTUNING = "cohen_coon_autotuning"
CONF_COHEN_COON_SETPOINT_EPSILON = "setpoint_epsilon"
CONF_COHEN_COON_ENABLED = "enabled"
CONF_COHEN_COON_STEP_CHANGE = "step_change" # how big of a step to make. has to be between 0 and 1.
CONF_COHEN_COON_MAX_SAMPLES = "max_samples"

def validate_pid(config):
    # control parameters
    if CONF_CONTROL_PARAMETERS not in config:
        raise cv.Invalid("Missing control parameters for PID controller")
    control_params = config[CONF_CONTROL_PARAMETERS]
    if CONF_KP not in control_params:
        raise cv.Invalid("Missing Kp parameter for PID controller")
    if CONF_KI not in control_params:
        raise cv.Invalid("Missing Ki parameter for PID controller")
    if CONF_KD not in control_params:
        raise cv.Invalid("Missing Kd parameter for PID controller")
    if CONF_DEFAULT_SETPOINT not in control_params:
        raise cv.Invalid("Missing default_setpoint parameter for PID controller")

    # input and output
    if CONF_INPUT_SENSOR not in config:
        raise cv.Invalid("Missing input sensor for PID controller")
    if CONF_FLOAT_OUTPUT not in config:
        raise cv.Invalid("Missing output actuator for PID controller")

    # relay autotuning parameters
    if CONF_RELAY_AUTOTUNING in config:
        relay_autotuning = config[CONF_RELAY_AUTOTUNING]
        if CONF_RELAY_LOW_MULT in relay_autotuning:
            low_mult = relay_autotuning[CONF_RELAY_LOW_MULT]
            if low_mult < 0 or low_mult > 1:
                raise cv.Invalid("low_power_multiplier must be a number between 0 and 1")
            if CONF_RELAY_HIGH_MULT not in relay_autotuning and low_mult >= 0.6:
                raise cv.Invalid("low_power_multiplier must be lower than 0.6 if high_power_multiplier is not set")
        if CONF_RELAY_HIGH_MULT in relay_autotuning:
            high_mult = relay_autotuning[CONF_RELAY_HIGH_MULT]
            if high_mult < 0 or high_mult > 1:
                raise cv.Invalid("high_power_multiplier must be a number between 0 and 1")
            if CONF_RELAY_LOW_MULT not in relay_autotuning and high_mult <= 0.3:
                raise cv.Invalid("high_power_multiplier must be higher than 0.3 if low_power_multiplier is not set")
        if CONF_RELAY_LOW_MULT in relay_autotuning and CONF_RELAY_HIGH_MULT in relay_autotuning:
            low_mult = relay_autotuning[CONF_RELAY_LOW_MULT]
            high_mult = relay_autotuning[CONF_RELAY_HIGH_MULT]
            if high_mult <= low_mult:
                raise cv.Invalid("high_power_multiplier must be higher than low_power_multiplier for relay autotuning")
        if relay_autotuning[CONF_RELAY_SETPOINT_CROSSING_COUNT] < 3:
            raise cv.Invalid("Too little crossings for relay autotuning. Ideally it should be at least 5.")

    # both autotuning methods selected check
    if (CONF_RELAY_AUTOTUNING in config and config[CONF_RELAY_AUTOTUNING][CONF_RELAY_ENABLED]) \
    and (CONF_COHEN_COON_AUTOTUNING in config and config[CONF_COHEN_COON_AUTOTUNING][CONF_COHEN_COON_ENABLED]):
        raise cv.Invalid("Two autotuning methods selected. Choose at most one")

    # cohen-coon
    if CONF_COHEN_COON_AUTOTUNING in config:
        cc_config = config[CONF_COHEN_COON_AUTOTUNING]
        if cc_config[CONF_COHEN_COON_STEP_CHANGE] <= 0 or cc_config[CONF_COHEN_COON_STEP_CHANGE] > 1:
            raise cv.Invalid("step_change must be a number between 0 and 1 for Cohen-Coon autotuning. Ideally, it should be between 0.2 and 0.8.")
        if cc_config[CONF_COHEN_COON_SETPOINT_EPSILON] <= 0:
            raise cv.Invalid("setpoint_epsilon must be a positive number for Cohen-Coon autotuning.")
        if cc_config[CONF_COHEN_COON_MAX_SAMPLES] <= 0:
            raise cv.Invalid("max_samples must be a positive integer for Cohen-Coon autotuning.")

    return config


CONFIG_SCHEMA = cv.All(
    cv.polling_component_schema("1s").extend(
        {
            cv.GenerateID(CONF_ID): cv.declare_id(pid),
            cv.Required(CONF_CONTROL_PARAMETERS): cv.Schema(
                {
                    cv.Required(CONF_KP): cv.float_,
                    cv.Required(CONF_KI): cv.float_,
                    cv.Required(CONF_KD): cv.float_,
                    cv.Required(CONF_DEFAULT_SETPOINT): cv.float_,
                    cv.Optional(CONF_FEEDFORWARD_VALUE, default=0.0): cv.float_ #type: ignore
                }
            ),
            cv.Required(CONF_INPUT_SENSOR): cv.use_id(sensor.Sensor),
            cv.Required(CONF_FLOAT_OUTPUT): cv.use_id(output.FloatOutput),
            cv.Optional(CONF_UPDATE_INTERVAL, default="1s"): cv.update_interval, # type: ignore
            cv.Optional(CONF_EXTERNAL_SETPOINT): cv.use_id(number.Number),
            cv.Optional(CONF_EXTERNAL_K_P): cv.use_id(number.Number),
            cv.Optional(CONF_EXTERNAL_K_I): cv.use_id(number.Number),
            cv.Optional(CONF_EXTERNAL_K_D): cv.use_id(number.Number),
            cv.Optional(CONF_EXTERNAL_ON_OFF_SWITCH): cv.use_id(switch.Switch),
            cv.Optional(CONF_ENABLED_BY_DEFAULT, default=True): cv.boolean, # type: ignore
            cv.Optional(CONF_RELAY_AUTOTUNING): cv.Schema(
                {
                    cv.Required(CONF_RELAY_ENABLED): cv.boolean, # type: ignore
                    cv.Optional(CONF_RELAY_SETPOINT_CROSSING_COUNT, default=5): cv.int_, # type: ignore
                    cv.Optional(CONF_RELAY_LOW_MULT, default=0.3): cv.float_, # type: ignore
                    cv.Optional(CONF_RELAY_HIGH_MULT, default=0.6): cv.float_, # type: ignore
                }
            ),
            cv.Optional(CONF_COHEN_COON_AUTOTUNING): cv.Schema(
                {
                    cv.Required(CONF_COHEN_COON_ENABLED): cv.boolean, # type: ignore
                    cv.Optional(CONF_COHEN_COON_SETPOINT_EPSILON, default=1e-1): cv.float_, # type: ignore
                    cv.Optional(CONF_COHEN_COON_STEP_CHANGE, default=0.3): cv.float_, # type: ignore
                    cv.Optional(CONF_COHEN_COON_MAX_SAMPLES, default=10000): cv.int_, # type: ignore
                }
            ),
        }
    ),
    validate_pid
)


async def to_code(config):
    # PIDComponent
    var = cg.new_Pvariable(config[CONF_ID], config[CONF_UPDATE_INTERVAL])
    await cg.register_component(var, config)

    # control parameters
    control_params = config[CONF_CONTROL_PARAMETERS]
    cg.add(var.setKp(control_params[CONF_KP]))
    cg.add(var.setKi(control_params[CONF_KI]))
    cg.add(var.setKd(control_params[CONF_KD]))
    cg.add(var.setUmin(0.0))
    cg.add(var.setUmax(1.0))
    cg.add(var.setUpdateInterval(config[CONF_UPDATE_INTERVAL]))
    cg.add(var.setDtFromMilliseconds(config[CONF_UPDATE_INTERVAL].total_milliseconds))
    cg.add(var.setSetpoint(control_params[CONF_DEFAULT_SETPOINT]))
    cg.add(var.setFeedforward(control_params[CONF_FEEDFORWARD_VALUE]))

    # optional parameters
    if CONF_EXTERNAL_SETPOINT in config:
        external_setpoint = await cg.get_variable(config[CONF_EXTERNAL_SETPOINT])
        cg.add(var.setExternalSetpoint(external_setpoint))
    if CONF_EXTERNAL_K_P in config:
        external_K_p = await cg.get_variable(config[CONF_EXTERNAL_K_P])
        cg.add(var.setExternalKp(external_K_p))
    if CONF_EXTERNAL_K_I in config:
        external_K_i = await cg.get_variable(config[CONF_EXTERNAL_K_I])
        cg.add(var.setExternalKi(external_K_i))
    if CONF_EXTERNAL_K_D in config:
        external_K_d = await cg.get_variable(config[CONF_EXTERNAL_K_D])
        cg.add(var.setExternalKd(external_K_d))
    if CONF_EXTERNAL_ON_OFF_SWITCH in config:
        on_off_switch = await cg.get_variable(config[CONF_EXTERNAL_ON_OFF_SWITCH])
        cg.add(var.setExternalOnOffSwitch(on_off_switch))
    cg.add(var.setEnabled(config[CONF_ENABLED_BY_DEFAULT]))

    # relay autotuning
    if CONF_RELAY_AUTOTUNING in config and config[CONF_RELAY_AUTOTUNING][CONF_RELAY_ENABLED]:
        cg.add(var.setShouldRelayAutotune(True))
        cg.add(var.setRelayAutotuningMaxSetpointCrossingCnt(config[CONF_RELAY_AUTOTUNING][CONF_RELAY_SETPOINT_CROSSING_COUNT]))
        if CONF_RELAY_LOW_MULT in config[CONF_RELAY_AUTOTUNING]:
            cg.add(var.setRelayAutotuningLowMult(config[CONF_RELAY_AUTOTUNING][CONF_RELAY_LOW_MULT]))
        if CONF_RELAY_HIGH_MULT in config[CONF_RELAY_AUTOTUNING]:
            cg.add(var.setRelayAutotuningHighMult(config[CONF_RELAY_AUTOTUNING][CONF_RELAY_HIGH_MULT]))

    # cohen-coon autotuning
    if CONF_COHEN_COON_AUTOTUNING in config and config[CONF_COHEN_COON_AUTOTUNING][CONF_COHEN_COON_ENABLED]:
        cg.add(var.setShouldCohenCoonAutotune(True))
        cg.add(var.setCohenCoonSetpointEpsilon(config[CONF_COHEN_COON_AUTOTUNING][CONF_COHEN_COON_SETPOINT_EPSILON]))
        cg.add(var.setCohenCoonStepChangeMultiplier(config[CONF_COHEN_COON_AUTOTUNING][CONF_COHEN_COON_STEP_CHANGE]))
        cg.add(var.setCohenCoonMaxSamples(config[CONF_COHEN_COON_AUTOTUNING][CONF_COHEN_COON_MAX_SAMPLES]))

    # input sensor
    input_sensor = await cg.get_variable(config[CONF_INPUT_SENSOR])
    cg.add(var.setInputSensor(input_sensor))

    # output actuator
    output_actuator = await cg.get_variable(config[CONF_FLOAT_OUTPUT])
    cg.add(var.setOutput(output_actuator))
