"""Optional web jog UI for the Dobot V1.0 (``pip install dobot-v1[server]``)."""

from .app import create_app, main
from .controller import ArmController

__all__ = ['ArmController', 'create_app', 'main']
