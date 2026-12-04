from esphome import automation
import esphome.codegen as cg
from esphome.components import time, uart
import esphome.config_validation as cv
from esphome.const import (
    CONF_ACTION,
    CONF_ID,
    CONF_SENSOR_DATAPOINT,
    CONF_TIME_ID,
    CONF_TIMEOUT,
)
from esphome.cpp_generator import MockObj
from esphome.types import ConfigType

CODEOWNERS = ["@Bl00d-B0b"]
DEPENDENCIES = ["uart"]
DOMAIN = "granwin"
MULTI_CONF = True

CONF_GRANWIN_ID = "granwin_id"
CONF_MCU_WATCHDOG = "mcu_watchdog"
CONF_ON_DATAPOINT_UPDATE = "on_datapoint_update"
CONF_ON_RESET = "on_reset"
CONF_RESET_TIME = "reset_time"

ACTION_REBOOT = "reboot"
ACTION_RESET = "reset"
ACTION_WARN = "warn"

# The MCU reports about once a minute and has no heartbeat
_TIMEOUT_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_TIMEOUT, default="5min"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(minutes=3)),
        ),
    }
)

MCU_WATCHDOG_SCHEMA = cv.typed_schema(
    {
        ACTION_REBOOT: _TIMEOUT_SCHEMA,
        ACTION_WARN: _TIMEOUT_SCHEMA,
        # holds TX low for reset_time, which restarts the MCU's UART
        ACTION_RESET: _TIMEOUT_SCHEMA.extend(
            {
                cv.Optional(CONF_RESET_TIME, default="500ms"): cv.All(
                    cv.positive_time_period_milliseconds,
                    cv.Range(
                        min=cv.TimePeriod(milliseconds=50),
                        max=cv.TimePeriod(seconds=5),
                    ),
                ),
            }
        ),
    },
    key=CONF_ACTION,
    default_type=ACTION_REBOOT,
    lower=True,
)

granwin_ns = cg.esphome_ns.namespace("granwin")
Granwin = granwin_ns.class_("Granwin", cg.Component, uart.UARTDevice)
GranwinDatapoint = granwin_ns.struct("GranwinDatapoint")

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Granwin),
            cv.Optional(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
            cv.Optional(CONF_MCU_WATCHDOG): MCU_WATCHDOG_SCHEMA,
            cv.Optional(CONF_ON_DATAPOINT_UPDATE): automation.validate_automation(
                {cv.Required(CONF_SENSOR_DATAPOINT): cv.uint8_t}
            ),
            # the MCU asks the module to forget its network settings
            cv.Optional(CONF_ON_RESET): automation.validate_automation({}),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "granwin", baud_rate=9600, require_tx=True, require_rx=True
)


async def register_granwin_child(
    var: MockObj, config: ConfigType, datapoint: int
) -> None:
    """Bind an entity to its hub and datapoint; its listener is registered last."""
    parent = await cg.get_variable(config[CONF_GRANWIN_ID])
    cg.add(var.set_granwin_parent(parent))
    cg.add(var.set_datapoint_id(datapoint))
    cg.add(var.register_listeners())


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    if (time_id := config.get(CONF_TIME_ID)) is not None:
        cg.add(var.set_time_id(await cg.get_variable(time_id)))
    if (watchdog := config.get(CONF_MCU_WATCHDOG)) is not None:
        cg.add(
            var.set_mcu_watchdog(
                watchdog[CONF_TIMEOUT].total_milliseconds,
                watchdog[CONF_ACTION] == ACTION_REBOOT,
            )
        )
        if watchdog[CONF_ACTION] == ACTION_RESET:
            uart.request_tx_break()
            cg.add(
                var.set_mcu_watchdog_reset(watchdog[CONF_RESET_TIME].total_milliseconds)
            )
    for conf in config.get(CONF_ON_DATAPOINT_UPDATE, []):
        callback = await automation.build_trigger_callback(
            [(GranwinDatapoint, "x")], conf, params=[(GranwinDatapoint, "x")]
        )
        cg.add(var.register_listener(conf[CONF_SENSOR_DATAPOINT], callback))
    for conf in config.get(CONF_ON_RESET, []):
        callback = await automation.build_trigger_callback([], conf, params=[])
        cg.add(var.add_on_reset_callback(callback))
