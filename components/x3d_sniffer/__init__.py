# Receiver for the Delta Dore X3D radio protocol (868.95 MHz) using an RFM69 (SX1231).
# Radio settings taken from mr-sven/x3d-rfm-esp32 (x3d-raw-monitor).
# Listen-only unless "controller:" is configured: the transmit code is not even compiled without it.
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import binary_sensor, climate, sensor, spi, switch, text_sensor
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
    ENTITY_CATEGORY_CONFIG,
)

CODEOWNERS = ["@nnccii"]
DEPENDENCIES = ["spi"]
AUTO_LOAD = ["sensor", "text_sensor", "binary_sensor", "switch", "climate"]

x3d_ns = cg.esphome_ns.namespace("x3d_sniffer")
X3DSniffer = x3d_ns.class_("X3DSniffer", cg.Component, spi.SPIDevice)
TransmitSwitch = x3d_ns.class_("TransmitSwitch", switch.Switch)
X3DClimate = x3d_ns.class_("X3DClimate", climate.Climate)
X3DRemoteClimate = x3d_ns.class_("X3DRemoteClimate", climate.Climate)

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
CONF_CONTROLLER_SLOT = "controller_slot"
CONF_CLIMATE = "climate"
CONF_CONTROLLER = "controller"
CONF_NETWORK = "network"
CONF_POWER = "power_dbm"
CONF_MAX_AIRTIME = "max_airtime_per_hour"
CONF_TRANSMIT_ALLOWED = "transmit_allowed"
CONF_RESULT = "result"
CONF_POLL_INTERVAL = "poll_interval"
CONF_BACKUP = "backup"
CONF_REMOTE_CLIMATE = "remote_climate"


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
        # Slot of this zone's receiver in our own network (controller mode), once paired.
        cv.Optional(CONF_CONTROLLER_SLOT, default=-1): cv.int_range(min=-1, max=15),
        # Thermostat entity: state read from the receiver; changes are written by the controller.
        cv.Optional(CONF_CLIMATE): climate.climate_schema(X3DClimate),
        # Receiver role: once this thermostat is paired with us (remote_pair()), its buttons drive this entity instead
        # of a heating relay. Needs "controller:" (we have to answer the thermostat).
        cv.Optional(CONF_REMOTE_CLIMATE): climate.climate_schema(X3DRemoteClimate),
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

CONTROLLER_SCHEMA = cv.Schema(
    {
        # Our own device id (3 bytes as they appear in frames). Must differ from every other X3D device.
        cv.Required(CONF_RADIO_ID): radio_id,
        # Network of our own. 0 is used by the Tydom Home: refused, so that the box is never disturbed.
        cv.Optional(CONF_NETWORK, default=4): cv.int_range(min=1, max=15),
        # RFM69HW PA1+PA2: -2..+13 dBm accepted (the high-power +20 dBm mode is never used).
        cv.Optional(CONF_POWER, default=9): cv.int_range(min=-2, max=13),
        # Transmit time per rolling hour. 868.7-869.2 MHz allows 0.1 % (3.6 s/h): stay below.
        cv.Optional(CONF_MAX_AIRTIME, default="3s"): cv.All(
            cv.positive_time_period_milliseconds, cv.Range(max=cv.TimePeriod(milliseconds=3600))
        ),
        cv.Required(CONF_TRANSMIT_ALLOWED): switch.switch_schema(
            TransmitSwitch,
            icon="mdi:radio-tower",
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="RESTORE_DEFAULT_OFF",
        ),
        cv.Optional(CONF_RESULT): text_sensor.text_sensor_schema(icon="mdi:message-reply-text"),
        # Pairings and anti-replay counter as text, e.g. "007f-12345": what restore() needs on a replacement board.
        cv.Optional(CONF_BACKUP): text_sensor.text_sensor_schema(
            icon="mdi:content-save", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        # Grouped read of 16 11 (setpoint + on / off) of every zone with a controller slot, 15 s after boot then
        # at this interval, so that the climate entities stay right without a Tydom. 0 = off.
        cv.Optional(CONF_POLL_INTERVAL, default="0s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Any(cv.Range(max=cv.TimePeriod(milliseconds=0)), cv.Range(min=cv.TimePeriod(minutes=2))),
        ),
    }
)


def _validate_controller(config):
    ctrl = config.get(CONF_CONTROLLER)
    if ctrl is None:
        if any(CONF_REMOTE_CLIMATE in th for th in config[CONF_THERMOSTATS]):
            raise cv.Invalid("remote_climate needs a controller")
        return config
    others = set(config[CONF_RAW_IGNORE]) | {th[CONF_RADIO_ID] for th in config[CONF_THERMOSTATS]}
    if CONF_BOX_ID in config:
        others.add(config[CONF_BOX_ID])
    if ctrl[CONF_RADIO_ID] in others:
        raise cv.Invalid("controller radio_id must differ from the box and from every known device")
    return config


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
            cv.Optional(CONF_CONTROLLER): CONTROLLER_SCHEMA,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(spi.spi_device_schema(cs_pin_required=True))
)
CONFIG_SCHEMA = cv.All(CONFIG_SCHEMA, _validate_controller)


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
        clim = await climate.new_climate(th[CONF_CLIMATE]) if CONF_CLIMATE in th else cg.nullptr
        cg.add(
            var.add_thermostat(
                th[CONF_RADIO_ID], th[CONF_ZONE], th[CONF_CONTROLLER_SLOT], temp, setpoint, battery, clim
            )
        )
    if CONF_CONTROLLER in config:
        ctrl = config[CONF_CONTROLLER]
        cg.add_define("USE_X3D_CONTROLLER")
        cg.add(
            var.set_controller(
                ctrl[CONF_RADIO_ID], ctrl[CONF_NETWORK], ctrl[CONF_POWER], ctrl[CONF_MAX_AIRTIME].total_milliseconds
            )
        )
        sw = await switch.new_switch(ctrl[CONF_TRANSMIT_ALLOWED])
        cg.add(sw.set_parent(var))
        cg.add(var.set_transmit_switch(sw))
        cg.add(var.set_poll_interval(ctrl[CONF_POLL_INTERVAL].total_milliseconds))
        if CONF_RESULT in ctrl:
            cg.add(var.set_result_sensor(await text_sensor.new_text_sensor(ctrl[CONF_RESULT])))
        if CONF_BACKUP in ctrl:
            cg.add(var.set_backup_sensor(await text_sensor.new_text_sensor(ctrl[CONF_BACKUP])))
        for th in config[CONF_THERMOSTATS]:
            if CONF_REMOTE_CLIMATE in th:
                cg.add(var.add_remote(th[CONF_RADIO_ID], await climate.new_climate(th[CONF_REMOTE_CLIMATE])))
