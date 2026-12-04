import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import CONF_ENUM_DATAPOINT, CONF_INT_DATAPOINT, CONF_OPTIONS
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

GranwinSelect = granwin_ns.class_("GranwinSelect", select.Select)


def datapoint_value(value: int) -> int:
    """Option key: the datapoint value."""
    return cv.uint32_t(value)


def ensure_option_map(value: dict) -> dict:
    value = cv.Schema({datapoint_value: cv.string_strict})(value)
    if not value:
        raise cv.Invalid("At least one option is required")
    names = list(value.values())
    if len(names) != len(set(names)):
        raise cv.Invalid("Option names must be unique")
    return value


CONFIG_SCHEMA = cv.All(
    select.select_schema(GranwinSelect).extend(
        {
            cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
            cv.Optional(CONF_ENUM_DATAPOINT): cv.uint8_t,
            cv.Optional(CONF_INT_DATAPOINT): cv.uint8_t,
            cv.Required(CONF_OPTIONS): ensure_option_map,
        }
    ),
    cv.has_exactly_one_key(CONF_ENUM_DATAPOINT, CONF_INT_DATAPOINT),
)


async def to_code(config: ConfigType) -> None:
    options_map = config[CONF_OPTIONS]
    var = await select.new_select(config, options=list(options_map.values()))
    cg.add(var.set_select_mappings(list(options_map.keys())))
    datapoint = config.get(CONF_ENUM_DATAPOINT, config.get(CONF_INT_DATAPOINT))
    await register_granwin_child(var, config, datapoint)
