import esphome.codegen as cg
from esphome.components import output, uart
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

DEPENDENCIES = ["uart"]

arduino_dimmer_ns = cg.esphome_ns.namespace("arduino_dimmer")
ArduinoDimmer = arduino_dimmer_ns.class_(
    "ArduinoDimmer", cg.Component, output.FloatOutput, uart.UARTDevice
)

CONFIG_SCHEMA = (
    output.FLOAT_OUTPUT_SCHEMA.extend(
        {
            cv.Required(CONF_ID): cv.declare_id(ArduinoDimmer),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "arduino_dimmer", baud_rate=115200, require_tx=True
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await output.register_output(var, config)
    await uart.register_uart_device(var, config)
