import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import (
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_MULTIPLY,
    CONF_NUMBER_DATAPOINT,
    CONF_STEP,
)
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, CONF_SIGNED, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

GranwinNumber = granwin_ns.class_("GranwinNumber", number.Number)


def validate_min_max(config: ConfigType) -> ConfigType:
    max_value = config[CONF_MAX_VALUE]
    min_value = config[CONF_MIN_VALUE]
    if max_value <= min_value:
        raise cv.Invalid("max_value must be greater than min_value")
    if min_value < 0 and not config[CONF_SIGNED]:
        raise cv.Invalid("a negative min_value needs signed: true")
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(GranwinNumber).extend(
        {
            cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
            cv.Required(CONF_NUMBER_DATAPOINT): cv.uint8_t,
            cv.Required(CONF_MAX_VALUE): cv.float_,
            cv.Required(CONF_MIN_VALUE): cv.float_,
            cv.Required(CONF_STEP): cv.positive_float,
            cv.Optional(CONF_MULTIPLY, default=1.0): cv.float_,
            cv.Optional(CONF_SIGNED, default=False): cv.boolean,
        }
    ),
    validate_min_max,
)


async def to_code(config: ConfigType) -> None:
    var = await number.new_number(
        config,
        min_value=config[CONF_MIN_VALUE],
        max_value=config[CONF_MAX_VALUE],
        step=config[CONF_STEP],
    )

    cg.add(var.set_write_multiply(config[CONF_MULTIPLY]))
    hub = await cg.add_variable(var.set_granwin_parent, config[CONF_GRANWIN_ID])

    cg.add(var.set_number_id(config[CONF_NUMBER_DATAPOINT]))
    if config[CONF_SIGNED]:
        cg.add(var.set_signed(True))
    register_granwin_child(hub, var)
