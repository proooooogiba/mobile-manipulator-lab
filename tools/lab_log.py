"""Wake MAVProxy 1.8.71's blocked telemetry writer before Python closes its queue."""

import atexit
import threading

from MAVProxy.modules.lib.mp_module import MPModule


class LabLog(MPModule):
    def unload(self):
        if not self.mpstate.status.exit:
            return
        for worker in threading.enumerate():
            if worker.name == "log_writer":
                self.mpstate.logqueue_raw.put(b"")
                worker.join(timeout=2)
                if worker.is_alive():
                    raise RuntimeError("MAVProxy log writer did not stop")
                self.mpstate.logfile.flush()
                self.mpstate.logfile_raw.flush()


def init(mpstate):
    module = LabLog(mpstate, "lab_log")
    # Ctrl+C bypasses the normal module unload loop.
    atexit.register(module.unload)
    return module
