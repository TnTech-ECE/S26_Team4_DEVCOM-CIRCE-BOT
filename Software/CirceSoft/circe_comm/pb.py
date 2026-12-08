"""
Generated protobuf modules.

    from circe_comm.pb import down, up

`up` is CirceBot -> CirceSoft (telemetry), `down` is CirceSoft -> CirceBot (commands).
CMake generates them from proto/ into this package at build time. When the package is
imported from the source tree (pytest) they are not there, so they are imported flat
from the build directory, which the test adds to PYTHONPATH.
"""

try:
    from . import CirceBot2CirceSoft_pb2 as up
    from . import CirceSoft2CirceBot_pb2 as down
except ImportError:
    import CirceBot2CirceSoft_pb2 as up
    import CirceSoft2CirceBot_pb2 as down

__all__ = ['down', 'up']
