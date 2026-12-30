from pathlib import Path

from esphome import automation
import esphome.codegen as cg
from esphome.components import (
    esp32_ble,
    esp32_ble_client,
    esp32_ble_tracker,
    text_sensor,
    time,
    web_server_base,
)
from esphome.components.esp32 import (
    add_partition,
    include_builtin_idf_component,
    require_vfs_dir,
)
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_MAC_ADDRESS, CONF_NAME, CONF_PASSWORD, CONF_TIME_ID, CONF_USERNAME

AUTO_LOAD = ["esp32_ble_client", "text_sensor", "web_server_base"]
DEPENDENCIES = ["esp32_ble_tracker", "wifi"]

CONF_MAX_KEYS = "max_keys"
CONF_MAX_NEARBY = "max_nearby"
CONF_SLOTS = "slots"
CONF_FIRST_KEY = "first_key"
CONF_ON_OPEN = "on_open"
CONF_WEB_BASE = "web_server_base_id"
TEXT_SENSORS = ("last_open", "last_presence", "last_event", "nearby", "found")

ns = cg.esphome_ns.namespace("itag_keys")
ItagKeys = ns.class_("ItagKeys", cg.Component, esp32_ble_tracker.ESPBTDeviceListener)
ItagSlot = ns.class_("ItagSlot", esp32_ble_client.BLEClientBase)

SLOT_SCHEMA = esp32_ble_tracker.ESP_BLE_DEVICE_SCHEMA.extend(
    {cv.GenerateID(): cv.declare_id(ItagSlot)}
).extend(cv.COMPONENT_SCHEMA)


def _slots(config):
    n = min(config[CONF_MAX_NEARBY], config[CONF_MAX_KEYS])
    esp32_ble.consume_connection_slots(n, "itag_keys")(config)
    web_server_base.add_httpd_clients(4, "itag_keys")
    return {**config, CONF_SLOTS: [SLOT_SCHEMA({}) for _ in range(n)]}


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ItagKeys),
            cv.GenerateID(CONF_WEB_BASE): cv.use_id(web_server_base.WebServerBase),
            cv.Required(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
            cv.Required(CONF_USERNAME): cv.All(cv.string_strict, cv.Length(min=1)),
            cv.Required(CONF_PASSWORD): cv.sensitive(cv.All(cv.string_strict, cv.Length(min=8))),
            cv.Optional(CONF_MAX_KEYS, default=10): cv.int_range(min=1, max=20),
            # Every nearby tag holds a connection; the ESP32 allows 9 at once
            cv.Optional(CONF_MAX_NEARBY, default=9): cv.int_range(min=1, max=9),
            cv.Optional(CONF_FIRST_KEY): cv.Schema(
                {
                    cv.Required(CONF_MAC_ADDRESS): cv.mac_address,
                    cv.Required(CONF_NAME): cv.string_strict,
                }
            ),
            **{cv.Optional(k): text_sensor.text_sensor_schema() for k in TEXT_SENSORS},
            cv.Optional(CONF_ON_OPEN): automation.validate_automation({}, single=True),
        }
    )
    .extend(esp32_ble_tracker.ESP_BLE_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA),
    _slots,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await esp32_ble_tracker.register_ble_device(var, config)

    base = await cg.get_variable(config[CONF_WEB_BASE])
    cg.add_define("USE_WEBSERVER_AUTH")
    cg.add_define("USE_WEBSERVER_AUTH_DIGEST")
    cg.add(base.set_auth_username(config[CONF_USERNAME]))
    cg.add(base.set_auth_password(config[CONF_PASSWORD]))
    cg.add(var.set_web_base(base))
    cg.add(var.set_time(await cg.get_variable(config[CONF_TIME_ID])))

    cg.add(var.set_max_keys(config[CONF_MAX_KEYS]))
    for conf in config[CONF_SLOTS]:
        slot = cg.new_Pvariable(conf[CONF_ID])
        await cg.register_component(slot, conf)
        await esp32_ble_tracker.register_client(slot, conf)
        cg.add(var.add_slot(slot))

    for key in TEXT_SENSORS:
        if key in config:
            sens = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(var, f"set_{key}_sensor")(sens))

    if first := config.get(CONF_FIRST_KEY):
        cg.add(var.set_first_key(first[CONF_MAC_ADDRESS].as_hex, first[CONF_NAME]))
    if CONF_ON_OPEN in config:
        await automation.build_automation(var.get_open_trigger(), [], config[CONF_ON_OPEN])

    html = (Path(__file__).parent / "index.html").read_bytes()
    arr = cg.RawExpression("{" + ",".join(str(b) for b in html) + "}")
    cg.add_global(
        cg.RawStatement(
            f"extern const uint8_t ITAG_KEYS_HTML[] = {arr};\n"
            f"extern const size_t ITAG_KEYS_HTML_LEN = {len(html)};"
        )
    )
    include_builtin_idf_component("spiffs")
    # stat(), rename() and remove() fail without this; the journals need them to rotate
    require_vfs_dir()
    add_partition("journal", "data", "spiffs", 0x20000)
