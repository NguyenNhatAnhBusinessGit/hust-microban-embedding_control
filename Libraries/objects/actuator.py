"""Your original entry point. See microban_control/actuator.py and servo.py.
Use STS3215(bus, ServoConfig(1)). The transport belongs to the shared bus.
"""

from microban_control import STS3215, Actuator, ActuatorState, ServoBus, ServoConfig

__all__ = ["Actuator", "ActuatorState", "ServoBus", "ServoConfig", "STS3215"]
