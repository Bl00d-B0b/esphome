import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import (
    CONF_ENUM_DATAPOINT,
    CONF_INT_DATAPOINT,
    CONF_OPTIMISTIC,
    CONF_OPTIONS,
)
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

GranwinSelect = granwin_ns.class_("GranwinSelect", select.Select)


def datapoint_value(value: int) -> int:
    """Option key: the 0-255 datapoint value. A named function, because the
    schema dumper can only name bare-callable wildcard keys."""
    return cv.int_range(0, 2**8 - 1)(value)


OPTIONS_MAP_SCHEMA = cv.Schema({datapoint_value: cv.string_strict})


def ensure_option_map(value: ConfigType) -> ConfigType:
    cv.check_not_templatable(value)
    value = OPTIONS_MAP_SCHEMA(value)

    # Keys are inherently unique in a parsed mapping; the option names must
    # be too, or an MCU report can only ever resolve to the first duplicate
    all_names = list(value.values())
    if len(all_names) != len(set(all_names)):
        raise cv.Invalid("Option names must be unique.")

    return value


CONFIG_SCHEMA = cv.All(
    select.select_schema(GranwinSelect).extend(
        {
            cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
            cv.Optional(CONF_ENUM_DATAPOINT): cv.uint8_t,
            cv.Optional(CONF_INT_DATAPOINT): cv.uint8_t,
            cv.Required(CONF_OPTIONS): ensure_option_map,
            cv.Optional(CONF_OPTIMISTIC, default=False): cv.boolean,
        }
    ),
    cv.has_exactly_one_key(CONF_ENUM_DATAPOINT, CONF_INT_DATAPOINT),
)


async def to_code(config: ConfigType) -> None:
    options_map = config[CONF_OPTIONS]
    var = await select.new_select(
        config, options=list(options_map.values()), fixed_options=True
    )
    cg.add(var.set_select_mappings(list(options_map.keys())))
    hub = await cg.add_variable(var.set_granwin_parent, config[CONF_GRANWIN_ID])
    if (enum_datapoint := config.get(CONF_ENUM_DATAPOINT, None)) is not None:
        cg.add(var.set_select_id(enum_datapoint))
    if (int_datapoint := config.get(CONF_INT_DATAPOINT, None)) is not None:
        cg.add(var.set_select_id(int_datapoint))
    cg.add(var.set_optimistic(config[CONF_OPTIMISTIC]))
    register_granwin_child(hub, var)
