"""Runs the planning functions of grip/plan.py in a process of its own.

A plan is many small numpy calculations. In the panel they share one processor core with the camera and sensor
messages (the GIL), which makes them more than ten times slower. In its own process a plan has a core to itself.

    planner = Planner()                                   # call() calculates here, in this process
    planner = Planner(processes=True).warm_up()           # ... in the worker process
    plan = planner.call(plan_put_into, held, rim, now)    # arguments and result have to be picklable
"""
import multiprocessing
import os
import signal
from concurrent.futures import ProcessPoolExecutor, TimeoutError
from concurrent.futures.process import BrokenProcessPool

POLL = 0.05          # s between two looks at whether to stop waiting


def _start():
    signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl+C is for the panel, close() ends the worker
    # so that the first plan does not wait for them
    import jetauto_panel.grip.plan                   # noqa: F401
    import jetauto_panel.navigation.tidy             # noqa: F401


class Planner:
    def __init__(self, processes=False):
        self.processes = processes
        self.pool = self._new_pool() if processes else None

    def _new_pool(self):
        return ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn'), initializer=_start)

    def warm_up(self):
        """Starts the worker without waiting for it: loading numpy and the planner takes a second."""
        if self.pool is not None:
            self.pool.submit(os.getpid)
        return self

    def call(self, function, *args, check=lambda: None):
        """function(*args). check() is called while waiting and may raise to give up."""
        if self.pool is None:
            return function(*args)
        try:
            future = self.pool.submit(function, *args)
            while True:
                check()
                try:
                    return future.result(POLL)
                except TimeoutError:
                    pass
        except BrokenProcessPool:             # the worker has died: calculate here, and start a new one
            self.pool = self._new_pool()
            return function(*args)

    def close(self):
        if self.pool is not None:
            self.pool.shutdown(wait=False, cancel_futures=True)
            self.pool = None
