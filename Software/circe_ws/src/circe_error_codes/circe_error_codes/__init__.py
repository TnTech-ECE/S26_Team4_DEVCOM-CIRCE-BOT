"""CIRCE error codes: one-byte hex codes shared by the Pi and the Teensy.

    from circe_error_codes import Code, INFO, hex_str

    Code.LIDAR_RAW_NO_DATA          # 0x14
    hex_str(Code.LIDAR_RAW_NO_DATA) # '0x14'
    INFO[Code.LIDAR_RAW_NO_DATA].cause

The table lives in config/error_codes.yaml; codes.py is generated from it.
"""

from .codes import INFO, SUBSYSTEMS, Code, Info
from .run_log import RunLog

__all__ = ['Code', 'Info', 'INFO', 'RunLog', 'SUBSYSTEMS', 'by_name', 'hex_str', 'info']


def hex_str(code):
    """'0x10' style text for a code."""
    return f'0x{int(code):02X}'


def info(code):
    """Info for a code (Code or int). KeyError if the number is not in the table."""
    try:
        return INFO[Code(code)]
    except ValueError:
        raise KeyError(hex_str(code)) from None


def by_name(name):
    """Code for a name such as 'LIDAR_RAW_NO_DATA'. KeyError if there is none."""
    return Code[name]
