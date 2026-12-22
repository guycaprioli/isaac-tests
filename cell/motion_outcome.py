"""One classification for every arm command result (issue #71, external review finding 2, work package B3).

Every code an arm command returns (cell.arm codes, the xArm SDK's APIState) is one of four outcomes:

* ``ok``: 0, the command ran.
* ``soft``: CODES_SOFT (100 wait timeout, 41 suction timeout or no object in the jaws, 101 a carry stopped by the hold
  watch). Not a controller fault; the caller retries or checks the result as it always did.
* ``refused``: the request was turned down before any motion (-6 TCP limit, -7 joint limit, -8 out of range, 12
  parameter error): unreachable or invalid. The arm is where it was. A refusal is retried only from a verified safe pose
  with another candidate; when the candidates run out the pick is abandoned before any descent. A refusal of a command
  issued from below the hover or with a phone on the cup cannot be retried that way and escalates to a stop.
* ``fault``: anything else: a positive controller error (1 has error, 2 warning, 9 not ready, a collision code), the
  emergency stop (-9), the z ceiling (-920, issue #66: a target or planned path above it, refused before sending; never
  cleared by auto-recovery, it is negative), the z floor (-921, issue #118: a TCP target below the table, pad or reject
  surface minus the margin, refused before sending; negative too), not connected (-1), not ready (-2), any other or unreadable code (an unknown state). The sequence
  ends at once: no further ordinary move, no gripper command; the run ends with a stop reason. The one exception is the
  existing recovery policy (cell.sorting.SortSettings.auto_recover AND the backend's auto_recover_allowed, sim backends
  only): a positive controller code is cleared with arm.recover() and the command counts as not done.
"""
from __future__ import annotations

import numbers

from cell.arm import (CODE_CEILING, CODE_EMERGENCY_STOP, CODE_FLOOR, CODE_HAS_ERROR, CODE_HAS_WARN, CODE_HOLD_LOST, CODE_JOINT_LIMIT, CODE_NOT_CONNECTED,
                      CODE_NOT_READY, CODE_OUT_OF_RANGE, CODE_PARAM_ERROR, CODE_STATE_NOT_READY, CODE_SUCTION_CUP_TOUT,
                      CODE_TCP_LIMIT, CODE_WAIT_FINISH_TIMEOUT)

OK, SOFT, REFUSED, FAULT = "ok", "soft", "refused", "fault"
RECOVERED = "recovered"            # a fault cleared by the auto-recovery policy (sim backends): the command did not run

CODES_SOFT = (CODE_WAIT_FINISH_TIMEOUT, CODE_SUCTION_CUP_TOUT, CODE_HOLD_LOST)
CODES_REFUSED = (CODE_TCP_LIMIT, CODE_JOINT_LIMIT, CODE_OUT_OF_RANGE, CODE_PARAM_ERROR)

_FAULT_KINDS = {CODE_CEILING: "ceiling refusal", CODE_FLOOR: "floor refusal", CODE_EMERGENCY_STOP: "emergency stop", CODE_NOT_CONNECTED: "not connected", CODE_NOT_READY: "not ready",
                CODE_STATE_NOT_READY: "controller not ready", CODE_HAS_ERROR: "controller error", CODE_HAS_WARN: "controller warning"}


def classify(code) -> str:
    """ok / soft / refused / fault for an arm command's return code. A code that is not an int is a fault."""
    if isinstance(code, bool) or not isinstance(code, numbers.Integral):
        return FAULT
    code = int(code)
    if code == 0:
        return OK
    if code in CODES_SOFT:
        return SOFT
    if code in CODES_REFUSED:
        return REFUSED
    return FAULT


def fault_kind(code) -> str:
    """A short name for a fault code (for the stop reason)."""
    if isinstance(code, numbers.Integral) and not isinstance(code, bool):
        code = int(code)
        if code in _FAULT_KINDS:
            return _FAULT_KINDS[code]
        return "controller error" if code > 0 else "unknown state"
    return "unknown state"


class ControllerError(Exception):
    """A command came back as a fault (or a refusal that cannot be retried) and the policy says stop.

    kind: the fault kind (fault_kind) or "refused" for an escalated refusal; reason: why a refusal escalated."""

    def __init__(self, code, where: str, error_code: int = 0, kind: str = "", reason: str = ""):
        self.code = int(code) if isinstance(code, numbers.Integral) else -999
        self.where, self.error_code = where, int(error_code or 0)
        self.kind = kind or fault_kind(code)
        self.reason = reason
        if self.kind == "refused":
            msg = f"move refused (code {self.code}) on {where}: {reason}"
        else:
            msg = f"controller code {self.code} on {where}, error {self.error_code} left standing"
        super().__init__(msg)

    @property
    def refused(self) -> bool:
        return self.kind == "refused"

    def stop_reason(self) -> str:
        """One line for SortResults.stop_reason and the RESULT stop line."""
        if self.refused:
            return f"refused: code {self.code} on {self.where}, {self.reason}"
        return f"fault: {self.kind} (code {self.code}, controller error {self.error_code}) on {self.where}"


def err_code(arm) -> int:
    """The controller's error code (get_err_warn_code), 0 when it cannot be read."""
    try:
        ec, ew = arm.get_err_warn_code()
        return int(ew[0]) if ec == 0 and ew else 0
    except Exception:
        return 0


def check(arm, code, where: str, auto_recover: bool = False, escalate: str = "") -> str:
    """Classify `code` and apply the policy: a fault raises ControllerError (unless `auto_recover` and the code is a
    positive controller code: arm.recover(), returns RECOVERED); a refusal with `escalate` (why it cannot be retried)
    raises ControllerError(kind "refused"); otherwise returns the outcome."""
    o = classify(code)
    if o == FAULT:
        if auto_recover and isinstance(code, numbers.Integral) and not isinstance(code, bool) and code > 0:
            arm.recover()
            return RECOVERED
        raise ControllerError(code, where, err_code(arm))
    if o == REFUSED and escalate:
        raise ControllerError(code, where, 0, kind="refused", reason=escalate)
    return o
