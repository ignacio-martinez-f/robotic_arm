"""USB and WiFi until phase 5: ports that exist and cannot be opened yet.

Each port gets its own module with the same interface (see stack_sim.py for
the list). USB and WiFi will be stack_usb.py and stack_wifi.py once there is
an agent.sh to raise the micro-ROS agent and a host bridge (arm_control) to
serve /joint_states from the arm. Until then both are THIS: published in
/link_state as not available, with the reason, so the screen shows them in
grey and says what is missing instead of hiding them (D15). set_port refuses
them with the same reason, because entry().available is false -- the node
does not need to know which port it is refusing.

Nothing below is ever asked to raise a stack: every method that would is
unreachable while available is false, and answers harmlessly if it were not.
"""

from barc_interfaces.msg import LinkPort


REASON = "pendiente: agente y puente de host, fase 5"


class StackPendiente:
    """A port with a name and a grace time, and nothing behind it yet."""

    clock = "real"
    silent_detail = ""

    def __init__(self, node, port, key, name, grace, found):
        self._node = node
        self.port, self.key, self.name = port, key, name
        # What its list is made of, for summary(): "puertos serie", "brazos
        # en la red". The real stack counts them; this one has none to count.
        self._found = found
        # Declared now so the parameter already has its place and its
        # proposed value (D12: 3 s USB, 10 s WiFi) when the stack arrives.
        node.declare_parameter("link_grace_" + key, grace)
        self._entry = LinkPort(available=False, unavailable_reason=REASON,
                               options=[], default_label="", help="",
                               folder="")

    @property
    def grace(self):
        return float(self._node.get_parameter("link_grace_" + self.key).value)

    def entry(self):
        return self._entry

    def rescan(self):
        return False

    def summary(self):
        return "%s: %d; %s" % (self._found, len(self._entry.options), REASON)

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
