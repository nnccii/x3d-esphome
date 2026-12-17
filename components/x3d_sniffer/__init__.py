# Listen-only receiver for the Delta Dore X3D radio protocol (868.95 MHz) using an RFM69 (SX1231).
# Radio settings taken from mr-sven/x3d-rfm-esp32 (x3d-raw-monitor). No transmit path: the radio is never put in TX mode.
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import binary_sensor, sensor, spi, text_sensor
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
)

CODEOWNERS = ["@nnccii"]
DEPENDENCIES = ["spi"]
AUTO_LOAD = ["sensor", "text_sensor", "binary_sensor"]

x3d_ns = cg.esphome_ns.namespace("x3d_sniffer")
X3DSniffer = x3d_ns.class_("X3DSniffer", cg.Component, spi.SPIDevice)

CONF_IRQ_PIN = "irq_pin"
CONF_FRAME = "frame"
CONF_CHIP = "chip"
CONF_FRAMES_OK = "frames_ok"
CONF_FRAMES_BAD = "frames_bad"
CONF_THERMOSTATS = "thermostats"
CONF_RADIO_ID = "radio_id"
CONF_ZONE = "zone"
CONF_TEMPERATURE = "temperature"
CONF_SETPOINT = "setpoint"
CONF_BATTERY_LOW = "battery_low"
CONF_BOX_ID = "box_id"
CONF_RAW_IGNORE = "raw_ignore"


def radio_id(value):
    """Device id as the 3 bytes appear in the frame (bytes 5-7), e.g. "a1b2c3"."""
    value = cv.string_strict(value).lower()
    if len(value) != 6 or any(c not in "0123456789abcdef" for c in value):
        raise cv.Invalid("radio id: 6 hex digits, e.g. a1b2c3")
    return int(value, 16)


THERMOSTAT_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_RADIO_ID): radio_id,
        # Slot of this zone in the controller (Tydom) network, used to decode its read/write messages.
        cv.Optional(CONF_ZONE, default=-1): cv.int_range(min=-1, max=15),
        cv.Optional(CONF_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_SETPOINT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            icon="mdi:thermostat",
        ),
        cv.Optional(CONF_BATTERY_LOW): binary_sensor.binary_sensor_schema(
            device_class="battery", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
    }
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(X3DSniffer),
            cv.Required(CONF_IRQ_PIN): pins.gpio_input_pin_schema,
            cv.Optional(CONF_FRAME): text_sensor.text_sensor_schema(icon="mdi:radio-tower"),
            cv.Optional(CONF_CHIP): text_sensor.text_sensor_schema(
                icon="mdi:chip", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ),
            cv.Optional(CONF_FRAMES_OK): sensor.sensor_schema(
                icon="mdi:counter",
                accuracy_decimals=0,
                state_class=STATE_CLASS_TOTAL_INCREASING,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_FRAMES_BAD): sensor.sensor_schema(
                icon="mdi:counter",
                accuracy_decimals=0,
                state_class=STATE_CLASS_TOTAL_INCREASING,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_BOX_ID): radio_id,
            cv.Optional(CONF_RAW_IGNORE, default=[]): cv.ensure_list(radio_id),
            cv.Optional(CONF_THERMOSTATS, default=[]): cv.ensure_list(THERMOSTAT_SCHEMA),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(spi.spi_device_schema(cs_pin_required=True))
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await spi.register_spi_device(var, config)
    cg.add(var.set_irq_pin(await cg.gpio_pin_expression(config[CONF_IRQ_PIN])))
    if CONF_FRAME in config:
        cg.add(var.set_frame_sensor(await text_sensor.new_text_sensor(config[CONF_FRAME])))
    if CONF_CHIP in config:
        cg.add(var.set_chip_sensor(await text_sensor.new_text_sensor(config[CONF_CHIP])))
    if CONF_FRAMES_OK in config:
        cg.add(var.set_ok_sensor(await sensor.new_sensor(config[CONF_FRAMES_OK])))
    if CONF_FRAMES_BAD in config:
        cg.add(var.set_bad_sensor(await sensor.new_sensor(config[CONF_FRAMES_BAD])))
    if CONF_BOX_ID in config:
        cg.add(var.set_box_id(config[CONF_BOX_ID]))
    for rid in config[CONF_RAW_IGNORE]:
        cg.add(var.add_raw_ignore(rid))
    for th in config[CONF_THERMOSTATS]:
        temp = await sensor.new_sensor(th[CONF_TEMPERATURE]) if CONF_TEMPERATURE in th else cg.nullptr
        setpoint = await sensor.new_sensor(th[CONF_SETPOINT]) if CONF_SETPOINT in th else cg.nullptr
        battery = (
            await binary_sensor.new_binary_sensor(th[CONF_BATTERY_LOW]) if CONF_BATTERY_LOW in th else cg.nullptr
        )
        cg.add(var.add_thermostat(th[CONF_RADIO_ID], th[CONF_ZONE], temp, setpoint, battery))
