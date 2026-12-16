"""KTP v1 protocol constants, command opcodes, and validation bounds."""

from __future__ import annotations

KTP_VERSION = 1
KTP_HEADER = 3  # ver, type, seq
KTP_CRC_LEN = 2
KTP_MAX_PACKET = 64
KTP_MAX_PAYLOAD = KTP_MAX_PACKET - KTP_HEADER - KTP_CRC_LEN
KTP_MAX_FRAME = KTP_MAX_PACKET + 4

KTP_NUM_SW = 2
KTP_NUM_LED = 2
KTP_LED_ALL = 0xFF

# Host -> board request types
KTP_PING = 0x01
KTP_GET_STATUS = 0x02
KTP_IDENTIFY = 0x03
KTP_SET_LED = 0x10
KTP_SET_FAILSAFE_LED = 0x11
KTP_CONFIG = 0x12
KTP_RELEASE = 0x13

# Board -> host reply types (echo request seq)
KTP_ACK = 0x80
KTP_INFO = 0x81
KTP_STATUS = 0x82
KTP_IDENTITY = 0x83

# Board -> host unsolicited types (rolling board tx_seq)
KTP_STATUS_STREAM = 0xA0
KTP_SW_EVENT = 0xA1

# ACK result codes
KTP_OK = 0
KTP_E_VERSION = 1
KTP_E_TYPE = 2
KTP_E_LENGTH = 3
KTP_E_PARAM = 4

# LED modes
KTP_LED_OFF = 0
KTP_LED_ON = 1
KTP_LED_BLINK = 2
KTP_LED_BREATHE = 3

LED_MODE_NAMES = {
    KTP_LED_OFF: "off",
    KTP_LED_ON: "on",
    KTP_LED_BLINK: "blink",
    KTP_LED_BREATHE: "breathe",
}

# Status flags
KTP_F_HOST_CONTROL = 0x01

# Reset cause bits
KTP_RST_PIN = 0x01
KTP_RST_POWER = 0x02
KTP_RST_SOFTWARE = 0x04
KTP_RST_IWDG = 0x08
KTP_RST_WWDG = 0x10
KTP_RST_LOWPOWER = 0x20

# Validation bounds
KTP_BLINK_MIN_MS = 10
KTP_BREATHE_MIN_MS = 200
KTP_LINK_TIMEOUT_MIN = 100
KTP_STATUS_MIN_MS = 10

# Device identity
KTP_DEVICE_NAME = b"KT_CART_SW"
KTP_DEVICE_TYPE = 0x4B01
KTP_NAME_LEN = 16
KTP_UID_LEN = 12
FW_MAJOR = 1
FW_MINOR = 1
DEFAULT_UID_HEX = "56495254494F424F41524401"  # 12 bytes ("VIRTIOBOARD\x01")

# RX feed return codes
KTP_RX_NONE = 0
KTP_RX_PACKET = 1
KTP_RX_ERR_FRAME = -1
KTP_RX_ERR_CRC = -2
