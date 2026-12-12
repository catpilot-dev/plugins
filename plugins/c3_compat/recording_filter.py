"""selfdrived.not_running_filter callback.

selfdrived raises processNotRunning (NO_ENTRY / SOFT_DISABLE) when any process
that should run is down. A dead recording-only process, for example loggerd
after the NVMe SSD drops off the PCIe link, must not block or end an
engagement. This callback removes those processes from the set. Every other
process stays in it, so a driving process down together with loggerd still
raises the event, and when the filtered set is empty selfdrived's own camera
and comm checks run as upstream.

RECORDING_PROCS is a closed list: nothing is added without the user's approval.
The hook runs on selfdrived's own fresh managerState, so this needs no
SubMaster and no SSD state. It never raises; on any internal error it returns
its input unchanged (the unfiltered, upstream behaviour).
"""
from openpilot.common.swaglog import cloudlog

RECORDING_PROCS = frozenset({"loggerd", "encoderd", "deleter", "uploader"})

_last_suppressed: tuple[str, ...] = ()


def on_not_running_filter(current):
  global _last_suppressed
  try:
    suppressed = tuple(sorted(current & RECORDING_PROCS))
    if suppressed != _last_suppressed:
      _last_suppressed = suppressed
      cloudlog.event("c3_recording_filter", suppressed=list(suppressed))
    return frozenset(current - RECORDING_PROCS)
  except Exception:
    return current
