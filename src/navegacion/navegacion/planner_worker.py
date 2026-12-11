"""Runs the path planner away from the control loop (no ROS dependencies).

A* or D* Lite on a 120 x 120 grid takes tens of milliseconds on a PC and several times more
on a Raspberry Pi: inside the 20 Hz control timer it would freeze the robot's commands. The
worker plans in its own thread: request() hands over a snapshot of everything the plan needs
(only the latest request is kept), poll() returns the latest result once. In synchronous mode
(background=False, used by tests) request() plans immediately.
"""

import threading


class PlannerWorker:
    def __init__(self, plan_fn, background: bool = True):
        self.plan_fn = plan_fn
        self.background = background
        self._lock = threading.Condition()
        self._request = None
        self._result = None
        self._busy = False
        self._stop = False
        self._thread = None
        if background:
            self._thread = threading.Thread(target=self._run, name="planner", daemon=True)
            self._thread.start()

    def request(self, request):
        if not self.background:
            self._result = self._safe_plan(request)
            return
        with self._lock:
            self._request = request
            self._lock.notify()

    def poll(self):
        """The newest finished result (once), or None."""
        with self._lock:
            result, self._result = self._result, None
            return result

    def busy(self) -> bool:
        with self._lock:
            return self._busy or self._request is not None

    def wait_idle(self, timeout: float = 5.0) -> bool:
        """Block until no request is pending or running (for tests)."""
        with self._lock:
            return self._lock.wait_for(lambda: not self._busy and self._request is None,
                                       timeout)

    def stop(self):
        with self._lock:
            self._stop = True
            self._lock.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _safe_plan(self, request):
        try:
            return self.plan_fn(request)
        except Exception as error:  # a planner bug must not kill the thread silently
            return {"token": request.get("token"), "cells": None, "error": repr(error)}

    def _run(self):
        while True:
            with self._lock:
                self._lock.wait_for(lambda: self._request is not None or self._stop)
                if self._stop:
                    return
                request, self._request = self._request, None
                self._busy = True
            result = self._safe_plan(request)
            with self._lock:
                self._result = result
                self._busy = False
                self._lock.notify_all()
