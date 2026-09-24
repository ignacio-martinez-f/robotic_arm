"""USB and WiFi: ports that exist and cannot be opened from here yet.

launch_agent.sh, which starts the micro-ROS agent, is interactive, and there
is no host bridge to serve /joint_states from the arm, so link_manager has
nothing it could raise behind either port.

WHY
  Each port gets its own module with the same interface (see stack_sim.py for
  the list). USB and WiFi get theirs once there is an agent stack script, the
  counterpart of sim_stack.sh, and a host bridge (arm_control). Meanwhile
  both are THIS: published in /link_state as not available, with the reason,
  so the screen shows them in grey and says what is missing instead of
  hiding them. set_port refuses them with the same reason, because
  entry().available is false -- the node does not need to know which port it
  is refusing.

WHAT IT DOES NOT DO
  Raise anything. Every method that would is unreachable while `available`
  is false, and answers harmlessly if it were not.
"""

from barc_interfaces.msg import LinkPort


# What the operator reads next to USB and WiFi, and what set_port answers.
REASON = ("not supported yet: no micro-ROS agent start that link_manager "
          "can call, and no host bridge")


class StackPending:
    """A port with a name and a grace time, and nothing behind it yet."""

    clock = "real"
    silent_detail = ""

    def __init__(self, node, port, key, name, grace, found):
        self._node = node
        self.port, self.key, self.name = port, key, name
        # What its list is made of, for summary(): "serial ports", "arms on
        # the network". The real stack counts them; this one has none.
        self._found = found
        # Declared now so the parameter already has its place and its
        # proposed grace (3 s over USB, 10 s over WiFi) when the stack
        # arrives.
        node.declare_parameter(f"link_grace_{key}", grace)
        self._entry = LinkPort(available=False, unavailable_reason=REASON,
                               options=[], default_label="", help="",
                               folder="")

    @property
    def grace(self):
        return float(self._node.get_parameter(f"link_grace_{self.key}").value)

    def entry(self):
        return self._entry

    def rescan(self):
        return False

    def summary(self):
        return f"{self._found}: {len(self._entry.options)}; {REASON}"

    def option_error(self, option):
        return REASON

    def label(self, option):
        return option

    def up(self, option):
        return None

    def down(self):
        return None

    def alive(self):
        return False

    def check(self):
        return "ok", "", ""

    def ready(self, node):
        return False

    def progress(self, node):
        return REASON

    def why_failed(self, node, proc, rc, waited):
        return REASON

    def repair_part(self):
        return None
