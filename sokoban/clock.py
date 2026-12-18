"""Real or simulated time, so the same loop runs live and in --sim."""
import time


class RealClock:
    sim = False

    def __init__(self, rate_hz):
        self.dt = 1.0 / rate_hz
        self._next = time.monotonic()

    def now(self):
        return time.monotonic()

    def tick(self):
        self._next += self.dt
        delay = self._next - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            self._next = time.monotonic()  # we are late, do not try to catch up


class SimClock:
    """Virtual time advances exactly dt per loop. speed=0 means as fast as possible."""
    sim = True

    def __init__(self, rate_hz, speed=1.0):
        self.dt = 1.0 / rate_hz
        self.speed = speed
        self.t = 0.0
        self._wall = time.monotonic()

    def now(self):
        return self.t

    def tick(self):
        self.t += self.dt
        if self.speed and self.speed > 0:
            self._wall += self.dt / self.speed
            delay = self._wall - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                self._wall = time.monotonic()
