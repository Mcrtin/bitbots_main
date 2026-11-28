# display.py imports rclpy and the ROS message packages. Where they are missing (laptop, CI), empty
# stub modules step in so the node's callbacks can still be tested.

import importlib.util
import sys
import types


def _stub(name):
    mod = types.ModuleType(name)
    mod.__path__ = []
    mod.__getattr__ = lambda attr: type(attr, (), {"__init__": lambda self, *a, **k: None})
    sys.modules[name] = mod


_STRATEGY_ROLES = {
    "ROLE_UNDEFINED": 0,
    "ROLE_IDLING": 1,
    "ROLE_OTHER": 2,
    "ROLE_STRIKER": 3,
    "ROLE_SUPPORTER": 4,
    "ROLE_DEFENDER": 5,
    "ROLE_GOALIE": 6,
}  # as in bitbots_msgs/msg/Strategy.msg

for top, subs in {
    "rclpy": ["node", "parameter", "clock", "action"],
    "bitbots_msgs": ["msg", "srv", "action"],
    "diagnostic_msgs": ["msg"],
    "std_msgs": ["msg"],
}.items():
    if importlib.util.find_spec(top) is None:
        _stub(top)
        for sub in subs:
            _stub(f"{top}.{sub}")
        if top == "bitbots_msgs":  # the stub knows the role constants, the real package has them anyway
            sys.modules["bitbots_msgs.msg"].Strategy = type("Strategy", (), _STRATEGY_ROLES)
