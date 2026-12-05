from esphome import automation
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import time, uart
from esphome.components.tuya import CONF_DATAPOINT_TYPE
import esphome.config_validation as cv
from esphome.const import CONF_ACTION, CONF_SENSOR_DATAPOINT, CONF_TIME_ID, CONF_TIMEOUT
from esphome.core import CORE, CoroPriority, coroutine_with_priority
from esphome.cpp_generator import MockObj
from esphome.types import ConfigType

CODEOWNERS = ["@Bl00d-B0b"]
DEPENDENCIES = ["uart"]
DOMAIN = "granwin"
MULTI_CONF = True

CONF_IGNORE_MCU_UPDATE_ON_DATAPOINTS = "ignore_mcu_update_on_datapoints"

CONF_ON_DATAPOINT_UPDATE = "on_datapoint_update"
CONF_ON_RESET = "on_reset"
CONF_MCU_WATCHDOG = "mcu_watchdog"

ACTION_REBOOT = "reboot"

granwin_ns = cg.esphome_ns.namespace("granwin")
Granwin = granwin_ns.class_("Granwin", cg.Component, uart.UARTDevice)

GranwinDatapoint = granwin_ns.struct("GranwinDatapoint")

DPTYPE_ANY = "any"
DPTYPE_RAW = "raw"
DPTYPE_BOOL = "bool"
DPTYPE_INT = "int"
DPTYPE_UINT = "uint"
DPTYPE_STRING = "string"
DPTYPE_ENUM = "enum"
DPTYPE_BITMASK = "bitmask"

# Automation argument type and the field forwarded
DATAPOINT_TYPES = {
    DPTYPE_ANY: (GranwinDatapoint, None),
    DPTYPE_RAW: (cg.std_vector.template(cg.uint8), "value_raw"),
    DPTYPE_BOOL: (cg.bool_, "value_uint"),
    DPTYPE_INT: (cg.int_, "value_uint"),
    DPTYPE_UINT: (cg.uint32, "value_uint"),
    DPTYPE_STRING: (cg.std_string, "value_string"),
    DPTYPE_ENUM: (cg.uint8, "value_uint"),
    DPTYPE_BITMASK: (cg.uint32, "value_uint"),
}


CONF_GRANWIN_ID = "granwin_id"
# sign-extend an integer from its size (the stock module never does)
CONF_SIGNED = "signed"

# The hub's dump_config prints each child's dump
DUMP_PUBLISHER = cg.HubFunction(
    "dump", cg.void, [], define="USE_GRANWIN_DUMP_PUBLISHER"
)


@coroutine_with_priority(CoroPriority.FINAL)
async def _register_listeners(var: MockObj) -> None:
    cg.add(var.register_listeners())


def register_granwin_child(hub: MockObj, var: MockObj) -> None:
    """Register the datapoint listeners of ``var`` after all other code, so the hub's own listeners come first."""
    CORE.add_job(_register_listeners, var)
    DUMP_PUBLISHER.add(hub, parent_ref(var).dump_child_config())


# the options of each action: one without effect is rejected
MCU_WATCHDOG_SCHEMA = cv.typed_schema(
    {
        ACTION_REBOOT: cv.Schema(
            {
                # the MCU has no heartbeat; an idle one reports about once a minute
                cv.Optional(CONF_TIMEOUT, default="5min"): cv.All(
                    cv.positive_time_period_milliseconds,
                    cv.Range(min=cv.TimePeriod(minutes=3)),
                ),
            }
        ),
    },
    key=CONF_ACTION,
    default_type=ACTION_REBOOT,
    lower=True,
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Granwin),
            cv.Optional(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
            cv.Optional(CONF_MCU_WATCHDOG): MCU_WATCHDOG_SCHEMA,
            cv.Optional(CONF_IGNORE_MCU_UPDATE_ON_DATAPOINTS): cv.ensure_list(
                cv.uint8_t
            ),
            cv.Optional(CONF_ON_DATAPOINT_UPDATE): automation.validate_automation(
                {
                    cv.Required(CONF_SENSOR_DATAPOINT): cv.uint8_t,
                    cv.Optional(CONF_DATAPOINT_TYPE, default=DPTYPE_ANY): cv.one_of(
                        *DATAPOINT_TYPES, lower=True
                    ),
                }
            ),
            # the MCU asks the module to forget its network settings
            cv.Optional(CONF_ON_RESET): automation.validate_automation({}),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    DOMAIN, baud_rate=9600, require_tx=True, require_rx=True
)


async def to_code(config: ConfigType) -> None:
    var = await uart.new_uart_component(config)
    if (time_id := config.get(CONF_TIME_ID)) is not None:
        await cg.add_variable(var.set_time_id, time_id)
    if watchdog := config.get(CONF_MCU_WATCHDOG):
        cg.add_define("USE_GRANWIN_MCU_WATCHDOG")
        cg.add(var.set_mcu_watchdog(watchdog[CONF_TIMEOUT].total_milliseconds))
    for dp in config.get(CONF_IGNORE_MCU_UPDATE_ON_DATAPOINTS, []):
        cg.add(var.add_ignore_mcu_update_on_datapoints(dp))
    for conf in config.get(CONF_ON_DATAPOINT_UPDATE, []):
        type_, field = DATAPOINT_TYPES[conf[CONF_DATAPOINT_TYPE]]
        forward = None
        if field is not None:
            forward = [getattr(MockObj("x", "."), field)]
        callback = await automation.build_trigger_callback(
            [(type_, "x")], conf, params=[(GranwinDatapoint, "x")], forward=forward
        )
        cg.add(var.register_listener(conf[CONF_SENSOR_DATAPOINT], callback))
    for conf in config.get(CONF_ON_RESET, []):
        callback = await automation.build_trigger_callback([], conf, params=[])
        cg.add(var.add_on_reset_callback(callback))
