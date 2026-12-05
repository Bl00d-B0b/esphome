import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import CONF_SENSOR_DATAPOINT
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, CONF_SIGNED, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

GranwinSensor = granwin_ns.class_("GranwinSensor", sensor.Sensor)

CONFIG_SCHEMA = sensor.sensor_schema(GranwinSensor).extend(
    {
        cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
        cv.Required(CONF_SENSOR_DATAPOINT): cv.uint8_t,
        cv.Optional(CONF_SIGNED, default=False): cv.boolean,
    }
)


async def to_code(config: ConfigType) -> None:
    var = await sensor.new_sensor(config)

    hub = await cg.add_variable(var.set_granwin_parent, config[CONF_GRANWIN_ID])

    cg.add(var.set_sensor_id(config[CONF_SENSOR_DATAPOINT]))
    if config[CONF_SIGNED]:
        cg.add(var.set_signed(True))
    register_granwin_child(hub, var)
