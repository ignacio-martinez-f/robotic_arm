# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""~/load_routine: the routine as it runs, compiled logic included.

READS   _joint_names  _home  _draft  _routines  _broken
WRITES  -
CALLS   _refresh (LibraryMixin)  _refuse_broken (LibraryMixin)  _summary
        (ConversionsMixin)  _zero_to_msg (ConversionsMixin)  _to_msg
        (ConversionsMixin)  _check_step (ValidationMixin)  MOTION_NAMES
        (ConversionsMixin)
"""

from barc_interfaces.msg import RoutineStep, SignalDecl, VariableDecl, WatchDecl

from barc_routine_logic import expr as logic_expr
from barc_routine_logic.program import compile_routine

from barc_routine_manager.routine import DRAFT_NAME


# barc_routine_logic's names for a signal's value type and its QoS, to the
# numbers SignalDecl carries.
VALUE_TYPES = {logic_expr.BOOL: SignalDecl.VALUE_BOOLEAN, logic_expr.NUM: SignalDecl.VALUE_NUMBER,
               logic_expr.STR: SignalDecl.VALUE_STRING, logic_expr.POSE: SignalDecl.VALUE_POSE}
QOS_CODES = {"reliable": SignalDecl.QOS_RELIABLE, "best_effort": SignalDecl.QOS_BEST_EFFORT,
             "latched": SignalDecl.QOS_LATCHED}
LOGIC_OPS = {name: getattr(RoutineStep, f"OP_{name}") for name in (
    "NONE", "WAIT", "WAIT_UNTIL", "SET", "PUBLISH", "END", "FAIL", "READ_POSE", "JUMP",
    "BRANCH", "LOOP", "CALL", "RETURN", "MOVE_BY", "PAUSE")}
WATCH_ACTIONS = {"pause": WatchDecl.ACTION_PAUSE, "stop": WatchDecl.ACTION_STOP,
                 "steps": WatchDecl.ACTION_STEPS}


class LoadingMixin:
    """Serves a routine as motion_controller runs it."""

    def _srv_load(self, req, res):
        if req.routine_name == DRAFT_NAME:
            # The draft, served like a routine: going to one of its points is
            # going to a taught point.
            if self._draft is None:
                res.success, res.message = False, "no teaching session is open"
                return res
            res.summary = self._summary(self._draft)
            res.summary.name = DRAFT_NAME
            res.steps = [self._to_msg(p) for p in self._draft.points]
            res.success = True
            res.message = f"the draft: {len(self._draft.points)} step(s)"
            return res
        self._refresh(req.routine_name)
        if self._refuse_broken(req.routine_name, res):
            res.summary.name = req.routine_name
            res.summary.problem = self._broken[req.routine_name][0]
            return res
        routine = self._routines.get(req.routine_name)
        if routine is None:
            res.success, res.message = False, f"no routine named '{req.routine_name}'"
            return res

        res.summary = self._summary(routine)
        res.work_zeros = [self._zero_to_msg(space, z)
                          for space, z in sorted(routine.work_zeros.items())]
        if routine.has_logic():
            return self._load_logic(routine, req, res)
        res.one_to_one = True
        res.steps = [self._to_msg(p) for p in routine.points]

        if not req.skip_limit_check:
            bad_idx, bad_why = [], []
            for i, p in enumerate(routine.points):
                why = self._check_step(p, routine)
                if why:
                    bad_idx.append(i)
                    label = p.get("name") or p.get("action") or i
                    bad_why.append(f"'{label}': {why}")
            res.invalid_indices = bad_idx
            res.invalid_reasons = bad_why
            if bad_idx:
                res.success = True          # it still loads, so it can be repaired
                res.message = (f"'{routine.name}' loaded with {len(bad_idx)} step(s) "
                               "that will not work")
                # NOT LOGGED. Reading is not an event: the Routines tab reads
                # every routine in the list to mark the ones that cannot run,
                # and a line per read would bury the log. The reasons travel
                # in the answer, and motion_controller says it out loud when
                # such a routine is actually asked to run.
                return res

        res.success = True
        res.message = f"'{routine.name}': {len(routine.points)} step(s)"
        return res

    def _load_logic(self, routine, req, res):
        """load_routine for a routine with signals or logic steps: compiled
        by barc_routine_logic into the flat list that runs, with what is
        wrong said per step (invalid_indices) and in the header."""
        c = compile_routine({**routine.logic, "points": routine.points},
                            self._joint_names, self._home)
        res.one_to_one = c.one_to_one
        res.header_problems = list(c.header_problems)
        for sig in c.signals:
            d = SignalDecl()
            d.name, d.topic, d.type, d.field = sig["name"], sig["topic"], sig["type"], sig["field"]
            d.direction = SignalDecl.DIR_SUB if sig["dir"] == "sub" else SignalDecl.DIR_PUB
            d.value_type = VALUE_TYPES[sig["value_type"]]
            d.stale = float(sig["stale"])
            d.qos = QOS_CODES[sig["qos"]]
            res.signal_decls.append(d)
        for var in c.variables:
            v = VariableDecl()
            v.name, v.type, v.initial = var["name"], VALUE_TYPES[var["type"]], var["initial"]
            v.scope, v.param = var["scope"], bool(var["param"])
            res.variable_decls.append(v)
        for w in c.watches:
            d = WatchDecl()
            d.when, d.action = w["when"], WATCH_ACTIONS[w["action"]]
            d.resume_when, d.resume, d.entry = w["resume_when"], bool(w["resume"]), int(w["entry"])
            res.watch_decls.append(d)

        bad = dict(c.step_problems)
        steps = []
        for i, st in enumerate(c.steps):
            if st["kind"] == "logic":
                m = RoutineStep()
                m.kind = RoutineStep.KIND_LOGIC
                m.op = LOGIC_OPS[st["op"]]
                m.condition = st["condition"]
                m.seconds = float(st["seconds"])
                m.has_timeout = bool(st["has_timeout"])
                m.names = list(st["names"])
                m.exprs = [str(e) for e in st["exprs"]]
                m.jump_to = int(st["jump_to"])
                m.text = st["text"]
                if st["motion"]:
                    m.motion_type = self.MOTION_NAMES[st["motion"]]
            else:
                # A computed point comes with 0 where its expressions go,
                # and the expressions in names/exprs.
                m = self._to_msg(st["src"])
                m.jump_to = -1
                m.names = list(st["names"])
                m.exprs = [str(e) for e in st["exprs"]]
                if not req.skip_limit_check and i not in bad:
                    why = self._check_step(st["src"], routine)
                    if why:
                        bad[i] = f"'{st['label']}': {why}"
            m.label = st["label"]
            m.depth = int(st["depth"])
            m.scope = st["scope"]
            m.stop_when, m.capture = st["stop_when"], st["capture"]
            steps.append(m)
        res.steps = steps
        res.invalid_indices = sorted(bad)
        res.invalid_reasons = [bad[i] for i in res.invalid_indices]
        res.success = True
        problems = len(res.invalid_indices) + len(res.header_problems)
        if problems:
            res.message = (f"'{routine.name}' loaded with {problems} problem(s) "
                           "that keep it from running")
        else:
            res.message = f"'{routine.name}': {len(steps)} step(s)"
        return res
