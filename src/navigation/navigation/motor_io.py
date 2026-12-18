"""Motor output behind an interface, reachable only through the SafetyGate."""

from typing import Protocol

from navigation.safety_gate import SafetyGate


class MotorFault(RuntimeError):
    """The motor driver could not apply a command."""


class MotorDriver(Protocol):
    """Hardware (or simulated) motors. Commands are normalized: -1..1 per wheel."""

    def set(self, left: float, right: float) -> None:
        """Apply wheel commands; raise MotorFault on failure."""

    def stop(self) -> None:
        """Both wheels to 0 right away; raise MotorFault on failure."""


class GatedMotor:
    """The only holder of the MotorDriver. write() always passes through SafetyGate.filter(),
    so no code path can move the wheels without the gate's consent. stop() needs no consent:
    stopping is always allowed."""

    def __init__(self, gate: SafetyGate, driver: MotorDriver):
        self._gate = gate
        self._driver = driver
        self.last_output: tuple[float, float] = (0.0, 0.0)

    def write(self, left: float, right: float, now: float) -> tuple[float, float]:
        output = self._gate.filter((left, right), now)
        if output == (0.0, 0.0):
            self._driver.stop()
        else:
            self._driver.set(*output)
        self.last_output = output
        return output

    def stop(self) -> None:
        self.last_output = (0.0, 0.0)
        self._driver.stop()


class FakeMotorDriver:
    """Records every command (tests and simulation)."""

    def __init__(self) -> None:
        self.left = 0.0
        self.right = 0.0
        self.history: list[tuple[float, float]] = []
        self.fail = False

    def set(self, left: float, right: float) -> None:
        if self.fail:
            raise MotorFault("simulated driver failure")
        self.left, self.right = left, right
        self.history.append((left, right))

    def stop(self) -> None:
        self.left, self.right = 0.0, 0.0
        self.history.append((0.0, 0.0))
        if self.fail:
            raise MotorFault("simulated driver failure")
