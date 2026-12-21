# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Whether move_group plans for the tool that is fitted.

At 1 Hz the planner's TCP (from /compute_fk) is compared with the tool's
(from TF), and the planner's 3D model with the fitted one. The verdict is
ExecutionState.model: link_manager relaunches move_group on STALE.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _base _fk_client _flange _joint_names _log _param_client _tf_buffer _tip
WRITES _model _model_asked_at _model_detail _model_future _model_tcp
CALLS  _publish_activity
"""

import math
import time

import numpy as np

import rclpy

from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from tf2_ros import TransformException

from barc_utils.fitted import MODEL_PARAM, read_fitted
from barc_utils.rotations import matrix_to_rpy, quat_to_matrix
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import EventLog


# The planner's TCP against the tool's (_check_model). The fitted file carries
# six decimals, so the two agree to far less than this when they are the same
# tool; a tool that differs by less than half a millimetre plans the same.
MODEL_POS_TOL = 5e-4          # [m]
MODEL_ANGLE_TOL = 0.002       # [rad]

# A /compute_fk unanswered this long is a move_group going down or still
# loading: UNKNOWN, and asked again.
MODEL_ANSWER_TIMEOUT = 3.0    # [s]


class ModelCheckMixin:
    """Whether move_group plans for the tool that is fitted."""

    # ---- The planner's TCP against the tool's ----

    def _check_model(self):
        """Ask move_group where its tcp is from the flange, and compare with TF.

        At 1 Hz, never waiting: the question goes out on one tick and its
        answer is read on a later one. move_group's tcp link was built when it
        started, with the tool fitted then (barc_utils.fitted); TF has the
        tool fitted now (tool_manager).

        Both links are asked in the BASE frame, for one same posture, and the
        TCP is what separates them. Not asked in the flange's frame: MoveIt
        turns the answer into another frame with the arm's CURRENT posture,
        not the one asked about, and an arm that has jogged a millimetre
        would read a TCP a millimetre off.

        And the tool's 3D model, which two tools with the same TCP need not
        share: move_group carries the fingerprint of the one it was started
        with as a parameter, and the fitted tool's is in the file tool_manager
        writes (barc_utils.fitted). Different: STALE as well.

        What comes out is ExecutionState.model: link_manager relaunches
        move_group on STALE and mode_manager holds TOOL_CHANGE until OK.
        """
        fut = self._model_future
        if fut is not None:
            fk, par = fut
            if fk.done() and par.done():
                self._model_future = None
                self._judge_model(fk.result(), par.result())
            elif time.monotonic() - self._model_asked_at > MODEL_ANSWER_TIMEOUT:
                self._model_future = None
                self._set_model(ExecutionState.MODEL_UNKNOWN,
                                "move_group is not answering /compute_fk")
            return
        if not self._fk_client.service_is_ready():
            self._set_model(ExecutionState.MODEL_UNKNOWN, "no /compute_fk: move_group is not up")
            return
        if not self._param_client.service_is_ready():
            self._set_model(ExecutionState.MODEL_UNKNOWN,
                            "move_group's parameters cannot be read yet")
            return
        req = GetPositionFK.Request()
        req.header.frame_id = self._base
        req.fk_link_names = [self._flange, self._tip]
        req.robot_state.joint_state.name = list(self._joint_names)
        req.robot_state.joint_state.position = [0.0] * len(self._joint_names)
        preq = GetParameters.Request()
        preq.names = [MODEL_PARAM]
        self._model_asked_at = time.monotonic()
        self._model_future = (self._fk_client.call_async(req),
                              self._param_client.call_async(preq))

    @staticmethod
    def _planner_model_id(par):
        """The model move_group was started with; empty for none (or a
        move_group started before tools had models, which has no parameter)."""
        if par is None or not par.values:
            return ""
        v = par.values[0]
        return v.string_value if v.type == ParameterType.PARAMETER_STRING else ""

    def _judge_model(self, res, par=None):
        """Compare the planner's TCP (from /compute_fk) with the fitted tool's and set
        the model state: OK, STALE or UNKNOWN. Called with each answer of the check."""
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS \
                or len(res.pose_stamped) != 2:
            # Not a verdict: a move_group that has just started answers with
            # an error until its model is loaded. One that has no tcp link at
            # all never gets past this, and a TOOL_CHANGE waiting on it ends
            # in mode_manager's timeout alarm, with this detail.
            code = res.error_code.val if res is not None else "none"
            self._set_model(ExecutionState.MODEL_UNKNOWN,
                            f"move_group answers /compute_fk for {self._tip} with "
                            f"error {code}")
            return
        try:
            tf = self._tf_buffer.lookup_transform(self._flange, self._tip, rclpy.time.Time())
        except TransformException:
            # The tool's TCP is not known yet (tool_manager not up): nothing
            # to compare with, and nothing to relaunch for.
            self._set_model(ExecutionState.MODEL_UNKNOWN,
                            f"no TF {self._flange} -> {self._tip}: is tool_manager up?")
            return
        flange, tip = res.pose_stamped[0].pose, res.pose_stamped[1].pose
        r_f = quat_to_matrix(flange.orientation)
        d = np.array([tip.position.x - flange.position.x,
                      tip.position.y - flange.position.y,
                      tip.position.z - flange.position.z])
        p = r_f.T @ d                                   # the planner's TCP
        r_planner = r_f.T @ quat_to_matrix(tip.orientation)
        t = tf.transform.translation
        tool = np.array([t.x, t.y, t.z])                # the tool's
        r_tool = quat_to_matrix(tf.transform.rotation)
        cos = (float(np.trace(r_planner.T @ r_tool)) - 1.0) / 2.0
        angle = math.acos(max(-1.0, min(1.0, cos)))
        self._model_tcp = [float(v) for v in p] + [float(v) for v in matrix_to_rpy(r_planner)]
        if np.linalg.norm(p - tool) <= MODEL_POS_TOL and angle <= MODEL_ANGLE_TOL:
            planner = self._planner_model_id(par)
            fitted = (read_fitted() or {}).get("model", "")
            if planner == fitted:
                self._set_model(ExecutionState.MODEL_OK, "")
                return
            self._set_model(ExecutionState.MODEL_STALE,
                            f"the planner has the 3D model '{planner or 'none'}' and the "
                            f"tool '{fitted or 'none'}'")
            return
        mm = lambda v: ", ".join(f"{x * 1000.0:.1f}" for x in v)  # noqa: E731
        self._set_model(ExecutionState.MODEL_STALE,
                        f"the planner's TCP is ({mm(p)}) mm from the flange and "
                        f"the tool's ({mm(tool)}) mm"
                        + (f", turned {math.degrees(angle):.1f} degrees apart"
                           if angle > MODEL_ANGLE_TOL else ""))

    def _set_model(self, model, detail):
        """Keep the model state and its detail; log and republish the activity when
        either changes."""
        if model == ExecutionState.MODEL_UNKNOWN:
            self._model_tcp = []
        if model == self._model and detail == self._model_detail:
            return
        was = self._model
        self._model, self._model_detail = model, detail
        if model == ExecutionState.MODEL_STALE and was != model:
            self._log(EventLog.LEVEL_WARN, f"the planner has another tool: {detail}")
        elif model == ExecutionState.MODEL_OK and was == ExecutionState.MODEL_STALE:
            self._log(EventLog.LEVEL_INFO, "the planner has the fitted tool's TCP")
        self._publish_activity()
