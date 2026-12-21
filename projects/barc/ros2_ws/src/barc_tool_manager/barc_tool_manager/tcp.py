# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Where the tool's working point and model sit on the flange: /tf_static
end_efector -> tcp and the file move_group starts with.

READS   _fitted _flange _log _model _spec _tcp_frame _tcp_lock _tcp_msg _tf
WRITES  _tcp_msg
CALLS   _publish_view (ModelViewMixin)
"""

import math

from barc_utils.fitted import fitted_path, write_fitted
from barc_utils.rotations import rpy_to_quat
from barc_interfaces.msg import EventLog


class TcpMixin:
    """The fitted tool's mount, sent to /tf_static and to the planner's file."""

    # ---- Where the tool sits on the flange ----
    def _placement(self):
        """Where the model's root sits on the flange: metres and radians."""
        block = (self._spec or {}).get("model") or {}
        xyz = [float(v) / 1000.0 for v in block.get("xyz_mm", [0.0, 0.0, 0.0])]
        rpy = [math.radians(float(v)) for v in block.get("rpy_deg", [0.0, 0.0, 0.0])]
        return xyz, rpy

    def _mount(self):
        m = (self._spec or {}).get("mount") or {}
        off = [float(v) / 1000.0 for v in m.get("tcp_mm", [0.0, 0.0, 0.0])]
        rpy = [math.radians(float(v)) for v in m.get("rpy_deg", [0.0, 0.0, 0.0])]
        com = [float(v) / 1000.0 for v in m.get("com_mm", [0.0, 0.0, 0.0])]
        return off, rpy, com, float(m.get("mass_kg", 0.0))

    def _publish_tcp(self):
        """Publish end_efector -> tcp on /tf_static, for the tool fitted now.

        Going through TF rather than editing the URDF is what makes the tool
        swappable at runtime: jogging in the tool frame and tool-relative goals
        both resolve through TF. With no tool the TCP sits on the flange, so the
        frame always exists.

        And to the file move_group is started with (barc_utils.fitted): the
        planner has a `tcp` link of its own, built when it starts, and TF is
        what motion_controller compares it with. When the two differ,
        link_manager relaunches move_group, which reads the file again, and
        the system is in TOOL_CHANGE meanwhile (ExecutionState.model)."""
        off, rpy, _com, _mass = self._mount()
        planner = sim = None
        if self._model is not None:
            xyz, mrpy = self._placement()
            planner = (self._model.planner_fragment(self._flange, xyz, mrpy),
                       self._model.planner_srdf(self._flange))
            sim = (self._model.sim_fragment(self._flange, xyz, mrpy),
                   self._model.sim_control(), self._model.sim_controllers())
        try:
            write_fitted(self._fitted or "", off, rpy, planner=planner, sim=sim)
        except OSError as exc:
            self._log(EventLog.LEVEL_ERROR,
                      f"cannot write {fitted_path()}: {exc}; move_group keeps "
                      "the TCP it was started with")
        qx, qy, qz, qw = rpy_to_quat(*rpy)
        with self._tcp_lock:
            tf = self._tcp_msg
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = self._flange
            tf.child_frame_id = self._tcp_frame
            tf.transform.translation.x, tf.transform.translation.y, \
                tf.transform.translation.z = off
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf.sendTransform(tf)
        self._publish_view()
