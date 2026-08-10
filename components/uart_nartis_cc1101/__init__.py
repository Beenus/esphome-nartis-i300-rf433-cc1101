# SPDX-License-Identifier: MIT
# Community NARTIS RF433-2 transport for ESPHome.

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components import uart
from esphome.const import CONF_ID
from esphome.core import ID

DEPENDENCIES = ["uart", "ring_buffer", "cc1101"]
AUTO_LOAD = ["uart", "ring_buffer", "cc1101"]
MULTI_CONF = True

CONF_CC1101_ID = "cc1101_id"
CONF_ADDRESS = "address"
CONF_REQUEST_GAP = "request_gap"
CONF_RX_TIMEOUT = "rx_timeout"
CONF_RETRIES = "retries"

ns = cg.esphome_ns.namespace("uart_nartis_cc1101")
UartNartisCc1101 = ns.class_("UartNartisCc1101", uart.UARTComponent, cg.Component)

def validate_address(value):
    s = cv.string_strict(value)
    if not s.isdigit() or len(s) != 12:
        raise cv.Invalid("address must be exactly 12 digits")
    return s

CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(UartNartisCc1101),
    cv.Required(CONF_CC1101_ID): cv.use_id(cg.esphome_ns.namespace("cc1101").class_("CC1101Component")),
    cv.Required(CONF_ADDRESS): validate_address,
    cv.Optional(CONF_REQUEST_GAP, default="100ms"): cv.positive_time_period_milliseconds,
    cv.Optional(CONF_RX_TIMEOUT, default="5000ms"): cv.positive_time_period_milliseconds,
    cv.Optional(CONF_RETRIES, default=1): cv.int_range(min=0, max=3),
}).extend(cv.COMPONENT_SCHEMA)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    radio = await cg.get_variable(config[CONF_CC1101_ID])
    cg.add(var.set_radio(radio))
    cg.add(var.set_address(config[CONF_ADDRESS]))
    cg.add(var.set_request_gap_ms(config[CONF_REQUEST_GAP]))
    cg.add(var.set_rx_timeout_ms(config[CONF_RX_TIMEOUT]))
    cg.add(var.set_retries(config[CONF_RETRIES]))
