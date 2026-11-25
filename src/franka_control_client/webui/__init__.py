"""Web control page for the robot apps (rollouts, data collection), see server.py."""
from franka_control_client.webui.hub import Button, Column, ControlHub, Stat

__all__ = ["Button", "Column", "ControlHub", "Stat", "add_ui_args", "start_from_args"]


def add_ui_args(parser) -> None:
    g = parser.add_argument_group("web control page")
    g.add_argument("--ui-host", default="127.0.0.1", help="0.0.0.0 to reach it from other machines")
    g.add_argument("--ui-port", type=int, default=8100, help="0 = no page")


def start_from_args(args, title: str):
    """The hub of a started control page, or None with --ui-port 0."""
    if not args.ui_port:
        return None
    from franka_control_client.webui.server import start_server

    hub = ControlHub(title)
    start_server(hub, args.ui_host, args.ui_port)
    return hub
