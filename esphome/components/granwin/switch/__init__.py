import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import CONF_SWITCH_DATAPOINT
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

GranwinSwitch = granwin_ns.class_("GranwinSwitch", switch.Switch)

CONFIG_SCHEMA = switch.switch_schema(GranwinSwitch).extend(
    {
        cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
        cv.Required(CONF_SWITCH_DATAPOINT): cv.uint8_t,
    }
)


async def to_code(config: ConfigType) -> None:
    var = await switch.new_switch(config)

    hub = await cg.add_variable(var.set_granwin_parent, config[CONF_GRANWIN_ID])

    cg.add(var.set_switch_id(config[CONF_SWITCH_DATAPOINT]))
    register_granwin_child(hub, var)
