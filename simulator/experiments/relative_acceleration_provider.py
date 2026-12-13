from dataclasses import dataclass
from collections import deque
from typing import Optional
import numpy as np


@dataclass
class AccelSample:
    """
    A single acceleration sample.

    Attributes:
        t:
            Timestamp in seconds.
        a:
            Acceleration vector, for example [ax, ay, az].
    """
    t: float
    a: np.ndarray


class AccelBuffer:
    """
    Time-ordered buffer for acceleration samples.

    Supports:
    - Adding acceleration samples
    - Finding two samples that bracket a requested timestamp
    - Linear interpolation
    - Removing old samples from the buffer
    """

    def __init__(self, max_duration: float = 2.0):
        """
        Args:
            max_duration:
                How many seconds of samples to keep in the buffer.
        """
        self.samples = deque()
        self.max_duration = max_duration

    def add_sample(self, t: float, a) -> None:
        """
        Add a new acceleration sample to the buffer.

        Args:
            t:
                Timestamp in seconds.
            a:
                Acceleration vector, for example [ax, ay, az].

        Notes:
            If samples arrive out of order, the buffer is sorted by timestamp.
            This is useful when remote samples are received over a network.
        """
        a = np.asarray(a, dtype=float)

        if self.samples and t < self.samples[-1].t:
            # Out-of-order arrival: insert and sort by timestamp.
            self.samples.append(AccelSample(t, a))
            self.samples = deque(sorted(self.samples, key=lambda s: s.t))
        else:
            self.samples.append(AccelSample(t, a))

        self._remove_old_samples()

    def interpolate(
        self,
        t: float,
        max_gap: Optional[float] = None,
    ) -> Optional[np.ndarray]:
        """
        Estimate acceleration at time t using linear interpolation.

        Args:
            t:
                Requested timestamp in seconds.
            max_gap:
                Optional maximum allowed time gap between the two samples
                used for interpolation.

                If the bracketing samples are farther apart than max_gap,
                interpolation is rejected and None is returned.

        Returns:
            Interpolated acceleration vector at time t, or None if interpolation
            is not possible.

        Notes:
            This method does not extrapolate. The requested timestamp must lie
            between the oldest and newest samples in the buffer.
        """
        if len(self.samples) < 2:
            return None

        # If t is outside the buffer time range, valid interpolation is impossible.
        if t < self.samples[0].t or t > self.samples[-1].t:
            return None

        for i in range(len(self.samples) - 1):
            s0 = self.samples[i]
            s1 = self.samples[i + 1]

            if s0.t <= t <= s1.t:
                dt = s1.t - s0.t

                if dt <= 0.0:
                    # Degenerate case: duplicate or invalid timestamps.
                    return s0.a.copy()

                if max_gap is not None and dt > max_gap:
                    return None

                alpha = (t - s0.t) / dt
                return (1.0 - alpha) * s0.a + alpha * s1.a

        return None

    def _remove_old_samples(self) -> None:
        """
        Remove samples that are older than max_duration.

        At least two samples are kept whenever possible, because interpolation
        requires two samples.
        """
        if not self.samples:
            return

        newest_t = self.samples[-1].t
        min_t = newest_t - self.max_duration

        while len(self.samples) > 2 and self.samples[0].t < min_t:
            self.samples.popleft()

    def newest_time(self) -> Optional[float]:
        """
        Returns:
            Timestamp of the newest sample, or None if the buffer is empty.
        """
        if not self.samples:
            return None
        return self.samples[-1].t

    def oldest_time(self) -> Optional[float]:
        """
        Returns:
            Timestamp of the oldest sample, or None if the buffer is empty.
        """
        if not self.samples:
            return None
        return self.samples[0].t


class RelativeAccelerationProvider:
    """
    Provides time-aligned relative acceleration from two drone acceleration streams.

    The provider maintains two acceleration buffers:
    - One for drone A
    - One for drone B

    For a requested time t, it interpolates both acceleration streams and returns:

        a_rel(t) = a_B(t) - a_A(t)

    Assumptions:
        - Drone clocks are synchronized.
        - Acceleration samples are expressed in the same coordinate frame.
        - Input timestamps represent measurement time, not message arrival time.
    """

    def __init__(
        self,
        buffer_duration: float = 2.0,
        max_interp_gap: float = 0.05,
    ):
        """
        Args:
            buffer_duration:
                How many seconds of acceleration samples to keep.

            max_interp_gap:
                Maximum allowed time gap between two samples used for
                interpolation.

                Example:
                    If the IMU runs at 100 Hz, the nominal sample period is
                    0.01 seconds. A value of 0.05 seconds allows interpolation
                    across gaps of up to 50 ms.
        """
        self.buffer_A = AccelBuffer(max_duration=buffer_duration)
        self.buffer_B = AccelBuffer(max_duration=buffer_duration)
        self.max_interp_gap = max_interp_gap

    def add_accel_A(self, t: float, a) -> None:
        """
        Add an acceleration sample from drone A.

        Args:
            t:
                Measurement timestamp in seconds.
            a:
                Acceleration vector of drone A.
        """
        self.buffer_A.add_sample(t, a)

    def add_accel_B(self, t: float, a) -> None:
        """
        Add an acceleration sample from drone B.

        Args:
            t:
                Measurement timestamp in seconds.
            a:
                Acceleration vector of drone B.
        """
        self.buffer_B.add_sample(t, a)

    def get_relative_accel(self, t: float) -> Optional[np.ndarray]:
        """
        Compute the relative acceleration at time t.

        Args:
            t:
                Requested timestamp in seconds.

        Returns:
            Relative acceleration vector:

                a_B(t) - a_A(t)

            or None if either acceleration stream cannot be interpolated at t.
        """
        a_A = self.buffer_A.interpolate(t, max_gap=self.max_interp_gap)
        a_B = self.buffer_B.interpolate(t, max_gap=self.max_interp_gap)

        if a_A is None or a_B is None:
            return None

        return a_B - a_A
    


rel_acc_provider = RelativeAccelerationProvider(
    buffer_duration=2.0,
    max_interp_gap=0.05,
)

# Local acceleration samples from drone A
rel_acc_provider.add_accel_A(10.00, [0.10, 0.00, 9.81])
rel_acc_provider.add_accel_A(10.01, [0.12, 0.01, 9.80])
rel_acc_provider.add_accel_A(10.02, [0.11, 0.01, 9.82])

# Remote acceleration samples received from drone B
rel_acc_provider.add_accel_B(10.005, [0.20, 0.02, 9.79])
rel_acc_provider.add_accel_B(10.015, [0.22, 0.01, 9.80])
rel_acc_provider.add_accel_B(10.025, [0.23, 0.02, 9.81])

# Filter prediction time
t_k = 10.012

a_rel = rel_acc_provider.get_relative_accel(t_k)

if a_rel is not None:
    print("Relative acceleration:", a_rel)
else:
    print("No valid relative acceleration is available at this time.")