import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import CONF_SENSOR_DATAPOINT
from esphome.types import ConfigType

from .. import CONF_GRANWIN_ID, Granwin, granwin_ns, register_granwin_child

DEPENDENCIES = ["granwin"]

CONF_BITMASK = "bitmask"

GranwinBinarySensor = granwin_ns.class_(
    "GranwinBinarySensor", binary_sensor.BinarySensor
)

CONFIG_SCHEMA = binary_sensor.binary_sensor_schema(GranwinBinarySensor).extend(
    {
        cv.GenerateID(CONF_GRANWIN_ID): cv.use_id(Granwin),
        cv.Required(CONF_SENSOR_DATAPOINT): cv.uint8_t,
        cv.Optional(CONF_BITMASK): cv.hex_uint32_t,
    }
)


async def to_code(config: ConfigType) -> None:
    var = await binary_sensor.new_binary_sensor(config)
    if (bitmask := config.get(CONF_BITMASK)) is not None:
        cg.add(var.set_bitmask(bitmask))
    await register_granwin_child(var, config, config[CONF_SENSOR_DATAPOINT])
