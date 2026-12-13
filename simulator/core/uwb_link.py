"""Physical UWB link model: received power -> frame loss, ranging noise, bias.

Replaces fixed loss percentages and a fixed range noise by one model driven
by the link budget (literature review "UWB Swarm Error Sources", 2026-10-18):

* received signal level  RSL = P_TX - PL0 - 10 n log10(d / 1 m) - S - F
  (IEEE 802.15.4a LOS path loss; S = slow log-normal shadowing per pair,
  Gauss-Markov in time; F = fast fading per frame, plus rare deep fades such
  as a ground bounce);
* packet error rate from the margin RSL - sensitivity: 1 % at 0 dB margin and
  one decade per dB (DW1000 datasheet: 1 % and 10 % PER lie about 1 dB apart);
* ranging error = noise with std sqrt(floor^2 + (sigma_sens 10^(-margin/20))^2)
  (precision ~ 1/sqrt(SNR)), plus the DW1000 range bias versus RSL of Decawave
  APS011 (channel 2, 64 MHz PRF; optionally corrected from a noisy RSL
  estimate), plus rare positive outliers (multipath).

Distance-independent loss (MAC / implementation, e.g. a missed RX buffer) is
not part of this model; it stays in ``FrameLoss``.

Radio settings fix the receiver sensitivity and the frame airtime; the
airtime sets the TDMA cycle (``ProtocolTiming.radio``). Sensitivities are
DW1000 datasheet values (20-byte payload, 1 % PER) shifted 1 dB for channel 2;
the 6.8 Mbps / 128 and / 512 and the 110 kbps / 1024 values are estimates.
The current Murmur firmware uses channel 2, 64 MHz PRF, 512 symbols, 6.8 Mbps
(bphero_uwb.c); the May 2026 ranging tests used 110 kbps / 1024.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

PairKey = tuple[int, int]

# -- radio settings ------------------------------------------------------------

PREAMBLE_SYMBOL_S = 1.01763e-6     # 64 MHz PRF preamble symbol
PHR_BITS = 21
REED_SOLOMON_FACTOR = 330.0 / 282.0  # RS(63,55) parity on the data field
CRC_BYTES = 2


@dataclass(frozen=True)
class RadioSetting:
    """One DW1000 PHY configuration (channel 2, 64 MHz PRF)."""

    name: str
    data_rate_bps: float
    preamble_symbols: int
    sensitivity_dbm: float          # 1 % PER, 20-byte payload
    sensitivity_source: str

    @property
    def sfd_symbols(self) -> int:
        return 64 if self.data_rate_bps < 200e3 else 8

    @property
    def shr_s(self) -> float:
        """Synchronisation header (preamble + SFD): transmit start -> RMARKER."""
        return (self.preamble_symbols + self.sfd_symbols) * PREAMBLE_SYMBOL_S

    @property
    def phr_s(self) -> float:
        rate = 110e3 if self.data_rate_bps < 200e3 else 850e3
        return PHR_BITS / rate

    def airtime_s(self, payload_bytes: int) -> float:
        """Frame duration for ``payload_bytes`` of MAC payload (CRC added)."""
        if payload_bytes < 0:
            raise ValueError("payload_bytes must be >= 0")
        bits = 8.0 * (payload_bytes + CRC_BYTES) * REED_SOLOMON_FACTOR
        return self.shr_s + self.phr_s + bits / self.data_rate_bps


RADIO_SETTINGS: dict[str, RadioSetting] = {
    s.name: s
    for s in (
        RadioSetting("6m8_p128", 6.8e6, 128, -90.0, "estimate (shorter preamble than the datasheet point)"),
        RadioSetting("6m8_p256", 6.8e6, 256, -92.0, "DW1000 datasheet -93 dBm, -1 dB channel 2"),
        RadioSetting("6m8_p512", 6.8e6, 512, -94.0, "estimate; current Murmur firmware (bphero_uwb.c)"),
        RadioSetting("850k_p1024", 850e3, 1024, -100.0, "DW1000 datasheet -101 dBm, -1 dB channel 2"),
        RadioSetting("110k_p1024", 110e3, 1024, -101.0, "setting of the May 2026 Murmur ranging tests; spec value quoted in guides"),
        RadioSetting("110k_p2048", 110e3, 2048, -105.0, "DW1000 datasheet -106 dBm, -1 dB channel 2"),
    )
}


def radio_setting(name: str) -> RadioSetting:
    try:
        return RADIO_SETTINGS[name]
    except KeyError:
        raise ValueError(
            f"unknown radio setting {name!r} ({', '.join(RADIO_SETTINGS)})"
        ) from None


# Frame payloads of the interleaved protocol [bytes] (MAC header included).
BEACON_PAYLOAD_BYTES = 12


def final_payload_bytes(cap: int) -> int:
    """FINAL: header + POLL TX, FINAL TX and one RESPONSE RX stamp per responder (5 B each)."""
    return 10 + 5 * (2 + int(cap))


def report_payload_bytes(node_count: int) -> int:
    """REPORT: header + up to N-1 ranges (id + 2-byte distance)."""
    return 10 + 3 * (int(node_count) - 1)


# -- APS011 range bias versus RSL (channel 2, 64 MHz PRF) ----------------------

APS011_RSL_DBM = np.asarray([-93.0, -89.0, -85.0, -81.0, -77.0, -73.0, -69.0, -65.0, -61.0])
APS011_BIAS_M = np.asarray([0.081, 0.071, 0.049, 0.035, 0.0, -0.051, -0.082, -0.100, -0.110])


def aps011_bias_m(rsl_dbm: float) -> float:
    """Range bias [m] at a received level (clamped to the table ends)."""
    return float(np.interp(float(rsl_dbm), APS011_RSL_DBM, APS011_BIAS_M))


RSL_BIAS_MODES = ("none", "aps011", "aps011_corrected")


@dataclass(frozen=True)
class LinkModel:
    """Parameters of the physical link (defaults: nominal values of the review)."""

    radio: RadioSetting = RADIO_SETTINGS["6m8_p128"]
    tx_power_dbm: float = -14.3            # regulatory limit -41.3 dBm/MHz x 500 MHz
    path_loss_1m_db: float = 50.5          # free space ch 2 (44.5) + 6 dB fitted to Murmur
    path_loss_exponent: float = 1.8        # 802.15.4a LOS 1.6-1.8
    shadowing_std_db: float = 2.0          # 802.15.4a LOS 0.8-2.2
    shadowing_time_constant_s: float = 2.0
    fading_std_db: float = 1.0             # per frame
    deep_fade_probability: float = 0.0     # per frame
    deep_fade_db: float = 12.0             # APS011 ground bounce up to 12 dB
    per_slope_decades_per_db: float = 1.0
    noise_floor_m: float = 0.025
    noise_at_sensitivity_m: float = 0.15
    rsl_bias: str = "aps011"
    rsl_estimate_std_db: float = 1.0       # for "aps011_corrected"
    outlier_probability: float = 0.005
    outlier_min_m: float = 0.10
    outlier_max_m: float = 0.50

    def __post_init__(self) -> None:
        for name in (
            "shadowing_std_db", "fading_std_db", "deep_fade_db", "per_slope_decades_per_db",
            "noise_floor_m", "noise_at_sensitivity_m", "rsl_estimate_std_db",
            "outlier_min_m", "outlier_max_m",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and >= 0")
        for name in ("deep_fade_probability", "outlier_probability"):
            value = float(getattr(self, name))
            if not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be in [0, 1]")
        if not self.path_loss_exponent > 0.0:
            raise ValueError("path_loss_exponent must be > 0")
        if not self.shadowing_time_constant_s > 0.0:
            raise ValueError("shadowing_time_constant_s must be > 0")
        if self.outlier_max_m < self.outlier_min_m:
            raise ValueError("outlier_max_m must be >= outlier_min_m")
        if self.rsl_bias not in RSL_BIAS_MODES:
            raise ValueError(f"rsl_bias must be one of {RSL_BIAS_MODES}")

    # -- deterministic parts -------------------------------------------------------
    def mean_rsl_dbm(self, distance_m: float) -> float:
        d = max(float(distance_m), 0.1)
        return self.tx_power_dbm - self.path_loss_1m_db - 10.0 * self.path_loss_exponent * math.log10(d)

    def margin_db(self, rsl_dbm: float) -> float:
        return float(rsl_dbm) - self.radio.sensitivity_dbm

    def packet_error_rate(self, rsl_dbm: float) -> float:
        """PER at a received level: 1 % at 0 dB margin, ``slope`` decades per dB."""
        exponent = -2.0 - self.per_slope_decades_per_db * self.margin_db(rsl_dbm)
        return 1.0 if exponent >= 0.0 else 10.0 ** exponent

    def noise_std_m(self, rsl_dbm: float) -> float:
        weak = self.noise_at_sensitivity_m * 10.0 ** (-self.margin_db(rsl_dbm) / 20.0)
        return math.hypot(self.noise_floor_m, weak)

    def range_for_margin_m(self, margin_db: float = 0.0) -> float:
        """Distance at which the mean RSL leaves ``margin_db`` above sensitivity."""
        budget = self.tx_power_dbm - self.path_loss_1m_db - self.radio.sensitivity_dbm - margin_db
        return 10.0 ** (budget / (10.0 * self.path_loss_exponent))


@dataclass
class LinkStats:
    frames: int = 0
    lost: int = 0
    ranges: int = 0
    outliers: int = 0
    margin_sum_db: float = 0.0
    min_margin_db: float = math.inf

    @property
    def loss_ratio(self) -> float:
        return self.lost / self.frames if self.frames else 0.0


@dataclass
class LinkChannel:
    """Stateful channel of one swarm: shadowing per pair, random draws."""

    model: LinkModel
    rng: np.random.Generator
    stats: LinkStats = field(default_factory=LinkStats)
    _shadow: dict = field(default_factory=dict, repr=False)   # pair -> (value dB, time)

    def shadowing_db(self, a: int, b: int, time_s: float) -> float:
        """Slow shadowing of the (unordered) pair at ``time_s`` (Gauss-Markov)."""
        std = self.model.shadowing_std_db
        if std == 0.0:
            return 0.0
        key = (min(a, b), max(a, b))
        state = self._shadow.get(key)
        if state is None:
            value = float(self.rng.normal(0.0, std))
        else:
            previous, t0 = state
            dt = max(float(time_s) - t0, 0.0)
            phi = math.exp(-dt / self.model.shadowing_time_constant_s)
            value = phi * previous + math.sqrt(1.0 - phi * phi) * float(self.rng.normal(0.0, std))
        self._shadow[key] = (value, float(time_s))
        return value

    def rsl_dbm(self, a: int, b: int, distance_m: float, time_s: float) -> float:
        """Received level without fast fading (what the range error depends on)."""
        return self.model.mean_rsl_dbm(distance_m) - self.shadowing_db(a, b, time_s)

    def frame_ok(self, a: int, b: int, distance_m: float, time_s: float) -> bool:
        """Draw whether one frame between ``a`` and ``b`` is received."""
        m = self.model
        rsl = self.rsl_dbm(a, b, distance_m, time_s)
        if m.fading_std_db > 0.0:
            rsl -= float(self.rng.normal(0.0, m.fading_std_db))
        if m.deep_fade_probability > 0.0 and self.rng.random() < m.deep_fade_probability:
            rsl -= m.deep_fade_db
        margin = m.margin_db(rsl)
        self.stats.frames += 1
        self.stats.margin_sum_db += margin
        self.stats.min_margin_db = min(self.stats.min_margin_db, margin)
        per = m.packet_error_rate(rsl)
        if per >= 1.0 or (per > 0.0 and self.rng.random() < per):
            self.stats.lost += 1
            return False
        return True

    def range_error_m(self, a: int, b: int, distance_m: float, time_s: float) -> float:
        """Noise + RSL bias + outlier of one range (antenna delays excluded)."""
        m = self.model
        rsl = self.rsl_dbm(a, b, distance_m, time_s)
        error = float(self.rng.normal(0.0, m.noise_std_m(rsl)))
        if m.rsl_bias == "aps011":
            error += aps011_bias_m(rsl)
        elif m.rsl_bias == "aps011_corrected":
            estimate = rsl + float(self.rng.normal(0.0, m.rsl_estimate_std_db))
            error += aps011_bias_m(rsl) - aps011_bias_m(estimate)
        if m.outlier_probability > 0.0 and self.rng.random() < m.outlier_probability:
            error += float(self.rng.uniform(m.outlier_min_m, m.outlier_max_m))
            self.stats.outliers += 1
        self.stats.ranges += 1
        return error
