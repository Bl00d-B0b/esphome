import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import CONF_SENSOR_DATAPOINT
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

GranwinTextSensor = granwin_ns.class_("GranwinTextSensor", text_sensor.TextSensor)

CONFIG_SCHEMA = text_sensor.text_sensor_schema(GranwinTextSensor).extend(
    {
        cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
        cv.Required(CONF_SENSOR_DATAPOINT): cv.uint8_t,
    }
)


async def to_code(config: ConfigType) -> None:
    var = await text_sensor.new_text_sensor(config)

    hub = await cg.add_variable(var.set_granwin_parent, config[CONF_GRANWIN_ID])

    cg.add(var.set_sensor_id(config[CONF_SENSOR_DATAPOINT]))
    register_granwin_child(hub, var)
