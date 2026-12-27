"""AegisLink dual-use GDL-90 + MAVLink deterministic telemetry firewall."""

from .engine.firewall import TelemetryFirewall
from .engine.types import Verdict

__all__ = ["TelemetryFirewall", "Verdict"]
__version__ = "0.1.0"
