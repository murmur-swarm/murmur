"""UWB radio medium for CrazySim (Murmur, Phase B).

Loaded by crazysim.py as ``--plugin uwb_medium.py:UwbMedium --plugin-config
cfg.json`` (lockstep only).  Each simulated Crazyflie runs a virtual DW1000
(firmware/sitl/vdw1000); this plugin is the air between them.  Wire format:
firmware/sitl/vdw1000/vdw_wire.h.

Model
-----
* Clocks: each node's DW1000 time is ``(t (1 + e) f + o) mod 2^40`` with f =
  499.2 MHz x 128, a constant frequency error e [ppm] and an offset o.
* Frames: the transmitter's configuration (rate, preamble, PRF) gives the
  synchronisation header SHR and the airtime (same formulas as
  simulator/core/uwb_link.py).  A delayed TX puts the digital RMARKER at the
  programmed time (low 9 bits ignored); the reported TX stamp adds the
  configured TX antenna delay.  Antenna emission adds the true TX antenna
  delay, arrival adds the time of flight from the MuJoCo poses (antenna
  offset rotated with the body, linear motion within the 1 ms step, speed
  of light in air 299 702 547 m/s as in the DW1000 firmware), the
  receiver adds its true RX antenna delay; the reported RX stamp subtracts
  the configured RX antenna delay and adds the per-reception error.
* Reception: the receiver must listen at the lock point (``acq_symbols``
  preamble symbols before the SFD) and must not be locked to another frame.
  A frame is lost silently with the packet error rate of uwb_link.py
  (received level with shadowing and per-frame fading).  Any other frame that
  overlaps it at the receiver and is not ``capture_db`` weaker corrupts it
  (RXFCE).  Frame filtering follows the receiver's DW1000 configuration
  (AFFREJ).  After a frame or error the receiver is off (no auto re-enable).
  The frame-wait timeout counts from the receiver turning on; by default it
  also aborts a frame being received (``rx_timeout_aborts_frame``).
* Per-reception timestamp error: RSL bias (uwb_link.aps011_bias_m), noise
  with std ``noise_std_m(rsl) * noise_scale`` and rare positive outliers.
  With ``noise_scale = 4/sqrt(6)`` the noise of a symmetric DS-TWR range
  equals uwb_link's per-range noise (the range is (2 e1 + e2 + e3) / 4 of the
  three reception errors); the bias carries over unchanged.
* The MCU is infinitely fast: commands take effect at the time of the tick
  or event the firmware was handling.

``"ideal": true`` turns off loss, fading, shadowing, noise, bias and outliers
(only clock effects and quantisation remain).
"""

from __future__ import annotations

import heapq
import importlib.util
import json
import math
import os
import struct
import sys
from dataclasses import dataclass, field

import numpy as np

C_LIGHT = 299_792_458.0
C_AIR = 299_702_547.0                      # c / 1.0003; DW1000 firmware convention
TICKS_PER_S = 499.2e6 * 128.0
MASK40 = (1 << 40) - 1
UUS_S = 512.0 / 499.2e6                     # dwt_setrxtimeout unit (1.0256 us)

# vdw_wire.h
EVT_RX_OK, EVT_RX_ERR, EVT_RX_TO, EVT_TX_DONE, EVT_ALARM = 1, 2, 3, 4, 5
CMD_CONFIG, CMD_TX, CMD_RXEN, CMD_TRXOFF, CMD_ALARM = 1, 2, 3, 4, 5
FLAG_DELAYED = 0x01
FLAG_CANCEL = 0x01

# deca_regs.h / deca_device_api.h
SYS_STATUS_RXPRD = 0x00000100
SYS_STATUS_RXSFDD = 0x00000200
SYS_STATUS_RXPHD = 0x00000800
SYS_STATUS_RXFCE = 0x00008000
SYS_STATUS_AFFREJ = 0x20000000
DWT_PRF_16M, DWT_PRF_64M = 1, 2
DWT_BR_110K, DWT_BR_850K, DWT_BR_6M8 = 0, 1, 2
FF_TYPE_BIT = {0: 0x002, 1: 0x008, 2: 0x010, 3: 0x020}   # beacon, data, ack, MAC cmd
FF_RESERVED = 0x040

RATE_BPS = {DWT_BR_110K: 110e3, DWT_BR_850K: 850e3, DWT_BR_6M8: 6.8e6}

HERE = os.path.dirname(os.path.abspath(__file__))
UWB_LINK_PATH = os.path.join(HERE, '..', '..', 'simulator', 'core', 'uwb_link.py')


def load_uwb_link(path: str = UWB_LINK_PATH):
    """Import simulator/core/uwb_link.py by path (numpy only, no package import)."""
    spec = importlib.util.spec_from_file_location('murmur_uwb_link', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module             # dataclasses look the module up
    spec.loader.exec_module(module)
    return module


def diff40(a: int, b: int) -> int:
    d = (a - b) & MASK40
    return d - (1 << 40) if d >= (1 << 39) else d


def symbol_s(prf: int) -> float:
    return 993.59e-9 if prf == DWT_PRF_16M else 1017.63e-9


def sfd_symbols(rate: int, ns_sfd: int) -> int:
    if rate == DWT_BR_110K:
        return 64
    if rate == DWT_BR_850K:
        return 16 if ns_sfd else 8
    return 8


@dataclass
class RadioConfig:
    chan: int = 5
    prf: int = DWT_PRF_16M
    plen: int = 64
    rate: int = DWT_BR_6M8
    ns_sfd: int = 0
    tx_ant: int = 0
    rx_ant: int = 0
    pan_id: int = 0
    addr16: int = 0
    frame_filter: int = 0
    configured: bool = False

    @property
    def shr_s(self) -> float:
        return (self.plen + sfd_symbols(self.rate, self.ns_sfd)) * symbol_s(self.prf)

    @property
    def sfd_s(self) -> float:
        return sfd_symbols(self.rate, self.ns_sfd) * symbol_s(self.prf)

    def airtime_s(self, frame_len: int) -> float:
        """Whole frame: SHR + PHR + data incl. FCS (uwb_link.RadioSetting rules)."""
        rate = RATE_BPS[self.rate]
        phr = 21.0 / (110e3 if rate < 200e3 else 850e3)
        bits = 8.0 * frame_len * (330.0 / 282.0)
        return self.shr_s + phr + bits / rate


@dataclass
class Frame:
    uid: int
    src: int
    data: bytes                 # without FCS
    frame_len: int              # incl. FCS
    t_start: float              # true time, start of preamble (digital, sender)
    t_dig: float                # true time of the digital RMARKER at the sender
    t_end: float                # true time, end of frame (digital, sender)
    tx_stamp: int
    aborted: bool = False


@dataclass
class Reception:
    frame: Frame
    rx: int
    t_start: float              # antenna, start of preamble at the receiver
    t_rmarker: float            # digital RMARKER at the receiver
    t_end: float                # digital end of frame at the receiver
    rsl_dbm: float              # with fading (decides loss and capture)
    rsl_mean_dbm: float         # without fading (decides bias and noise)
    distance_m: float
    lost: bool
    error_s: float              # timestamp error (bias + noise + outlier)


@dataclass
class Node:
    idx: int
    ppm: float
    offset: int
    tx_delay_err: int = 0       # true minus configured antenna delay [ticks]
    rx_delay_err: int = 0
    cfg: RadioConfig = field(default_factory=RadioConfig)
    rx_session: int = 0         # increments on every RX on/off change
    rx_on: bool = False
    rx_on_time: float = math.inf
    rx_timeout_at: float = math.inf
    locked: Reception | None = None
    tx_frame: Frame | None = None      # pending or on air
    alarm_session: int = 0


@dataclass
class Stats:
    frames: int = 0
    tx_late_chip: int = 0
    tx_late_medium: int = 0
    tx_aborted: int = 0
    receptions: int = 0
    rx_ok: int = 0
    lost_link: int = 0
    not_listening: int = 0
    busy: int = 0
    collisions: int = 0
    filtered: int = 0
    rx_timeouts: int = 0
    aborted_by_timeout: int = 0
    injected: int = 0
    alarms: int = 0
    events: int = 0


class UwbMedium:
    def __init__(self, sim, config_path: str | None, seed: int | None):
        cfg = {}
        if config_path:
            with open(config_path) as fh:
                cfg = json.load(fh)
        self.cfg = cfg
        self.sim = sim
        n = sim.num_agents
        if cfg.get('seed') is not None:
            seed = int(cfg['seed'])
        self.rng = np.random.default_rng(None if seed is None else [int(seed), 0x5557_4221])
        self.ideal = bool(cfg.get('ideal', False))
        self.ul = load_uwb_link(cfg.get('uwb_link_path', UWB_LINK_PATH))
        self.link_overrides = dict(cfg.get('link', {}))
        if self.ideal:
            self.link_overrides.update(shadowing_std_db=0.0, fading_std_db=0.0, deep_fade_probability=0.0,
                                       noise_floor_m=0.0, noise_at_sensitivity_m=0.0, rsl_bias='none',
                                       outlier_probability=0.0)
        self._models: dict = {}
        self.channel = self.ul.LinkChannel(model=self._model(RadioConfig(prf=DWT_PRF_64M, plen=512)),
                                           rng=self.rng)
        self.noise_scale = float(cfg.get('noise_scale', 4.0 / math.sqrt(6.0)))
        self.acq_symbols = int(cfg.get('acq_symbols', 64))
        self.capture_db = float(cfg.get('capture_db', 10.0))
        self.timeout_aborts = bool(cfg.get('rx_timeout_aborts_frame', True))
        self.immediate_tx_s = float(cfg.get('immediate_tx_startup_us', 5.0)) * 1e-6
        self.antenna = np.asarray(cfg.get('antenna_offset_m', [0.0, 0.0, 0.01]), dtype=float)
        self.lossless = self.ideal or bool(cfg.get('lossless', False))
        self.c_prop = float(cfg.get('propagation_speed', C_AIR))   # radio speed in air
        # Extra loss per reception by frame type (first payload byte), e.g.
        # {"B": 0.1, "P": 0.05}: drops independently of the link model, like
        # FrameLoss of simulator/core/uwb_protocol.py (Table V tests).
        self.frame_loss = {str(k): float(v) for k, v in cfg.get('frame_loss', {}).items()}
        self._loss_rng = np.random.default_rng(None if seed is None else [int(seed), 0x4C4F5353])

        ppm = cfg.get('clock_ppm', 'uniform:10')
        offs = cfg.get('clock_offset', 'random')
        dly = cfg.get('antenna_delay_error_ticks', 0)
        self.nodes: list[Node] = []
        for i in range(n):
            if isinstance(ppm, list):
                e = float(ppm[i])
            elif isinstance(ppm, str) and ppm.startswith('uniform:'):
                e = float(self.rng.uniform(-1.0, 1.0) * float(ppm.split(':')[1]))
            else:
                e = float(ppm)
            if offs == 'random':
                o = int(self.rng.integers(0, 1 << 40))
            elif isinstance(offs, list):
                o = int(offs[i]) & MASK40
            else:
                o = int(offs) & MASK40
            if isinstance(dly, str) and dly.startswith('normal:'):
                s = float(dly.split(':')[1])
                tx_e, rx_e = (int(round(v)) for v in self.rng.normal(0.0, s, 2))
            else:
                tx_e = rx_e = int(dly)
            self.nodes.append(Node(i, e, o, tx_e, rx_e))
        print('[uwb] nodes: ' + ', '.join(f'{nd.idx}: {nd.ppm:+.3f} ppm' for nd in self.nodes))

        self._queue: list = []
        self._seq = 0
        self._uid = 0
        self._receptions: list[list[Reception]] = [[] for _ in range(n)]
        self.stats = Stats()
        self._t_now = 0.0
        self._t_step = 0.0
        trace = cfg.get('trace_out')
        self._trace = open(trace, 'w') if trace else None
        self._trace_frames = bool(cfg.get('trace_frames', True))
        self._emit({'ev': 'init', 'seed': seed, 'ideal': self.ideal, 'config': cfg,
                    'nodes': [{'idx': nd.idx, 'ppm': nd.ppm, 'offset': nd.offset,
                               'tx_delay_err': nd.tx_delay_err, 'rx_delay_err': nd.rx_delay_err}
                              for nd in self.nodes]})

    # ------------------------------------------------------------- models
    def _model(self, rc: RadioConfig):
        key = (rc.rate, rc.plen)
        if key not in self._models:
            name = {DWT_BR_6M8: '6m8', DWT_BR_850K: '850k', DWT_BR_110K: '110k'}[rc.rate] + f'_p{rc.plen}'
            radio = self.ul.RADIO_SETTINGS.get(name)
            if radio is None:
                radio = self.ul.RADIO_SETTINGS['6m8_p512']
                print(f'[uwb] warning: no sensitivity for {name}, using 6m8_p512')
            self._models[key] = self.ul.LinkModel(radio=radio, **self.link_overrides)
        return self._models[key]

    # ------------------------------------------------------------- clocks
    def local(self, node: Node, t: float) -> int:
        return int(round(t * (1.0 + node.ppm * 1e-6) * TICKS_PER_S)) + node.offset & MASK40

    def true_time(self, node: Node, ticks: int, t_ref: float) -> float:
        """True time near t_ref at which the node's clock reads ``ticks``."""
        return t_ref + diff40(ticks, self.local(node, t_ref)) / (TICKS_PER_S * (1.0 + node.ppm * 1e-6))

    # ------------------------------------------------------------ geometry
    def antenna_pos(self, i: int, t: float) -> np.ndarray:
        pos, q = self.sim.agent_pose(i)            # q = (x, y, z, w)
        x, y, z, w = q
        rot = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        return pos + rot @ self.antenna + self.sim.agent_velocity(i) * (t - self._t_step)

    # --------------------------------------------------------------- queue
    def _push(self, t: float, kind: str, *args) -> None:
        self._seq += 1
        heapq.heappush(self._queue, (t, self._seq, kind, args))

    def _emit(self, rec: dict) -> None:
        if self._trace is not None:
            self._trace.write(json.dumps(rec) + '\n')

    # ------------------------------------------------- crazysim interface
    def step_data(self, agent_id: int, t: float) -> bytes:
        self._t_step = t
        return struct.pack('<Q', self.local(self.nodes[agent_id], t))

    def on_output(self, agent_id: int, t: float, data: bytes) -> None:
        if os.environ.get('UWB_DEBUG'):
            print(f'[uwb] out node {agent_id} t={t:.6f}: {data.hex()}')
        node = self.nodes[agent_id]
        off = 0
        while off + 3 <= len(data):
            ctype, clen = data[off], struct.unpack_from('<H', data, off + 1)[0]
            payload = data[off + 3:off + 3 + clen]
            off += 3 + clen
            if ctype == CMD_CONFIG:
                self._cmd_config(node, payload)
            elif ctype == CMD_TX:
                self._cmd_tx(node, t, payload)
            elif ctype == CMD_RXEN:
                self._cmd_rxen(node, t, payload)
            elif ctype == CMD_TRXOFF:
                self._cmd_trxoff(node, t)
            elif ctype == CMD_ALARM:
                self._cmd_alarm(node, t, payload)
            else:
                print(f'[uwb] node {agent_id}: unknown command {ctype}')

    def run_until(self, t_end: float) -> None:
        while self._queue and self._queue[0][0] < t_end:
            t, _, kind, args = heapq.heappop(self._queue)
            self._t_now = t
            getattr(self, '_ev_' + kind)(t, *args)

    def close(self) -> None:
        s = self.stats
        print(f'[uwb] frames {s.frames}, receptions {s.receptions}: ok {s.rx_ok}, lost {s.lost_link}, '
              f'collisions {s.collisions}, filtered {s.filtered}, not listening {s.not_listening}, '
              f'busy {s.busy}, injected {s.injected}, timeouts {s.rx_timeouts} (aborting {s.aborted_by_timeout}), '
              f'late TX chip {s.tx_late_chip} / medium {s.tx_late_medium}')
        self._emit({'ev': 'stats', **s.__dict__})
        if self._trace is not None:
            self._trace.close()

    # ---------------------------------------------------------- commands
    def _cmd_config(self, node: Node, p: bytes) -> None:
        chan, prf, plen, rate, ns_sfd, tx_ant, rx_ant, pan, addr, ff, _ = struct.unpack_from('<BBHBBHHHHHH', p)
        node.cfg = RadioConfig(chan, prf, plen, rate, ns_sfd, tx_ant, rx_ant, pan, addr, ff, True)

    def _rx_off(self, node: Node) -> None:
        node.rx_on = False
        node.rx_on_time = math.inf
        node.rx_timeout_at = math.inf
        node.locked = None
        node.rx_session += 1

    def _cmd_trxoff(self, node: Node, t: float) -> None:
        self._rx_off(node)
        f = node.tx_frame
        if f is not None and not f.aborted:
            if t < f.t_start:
                f.aborted = True            # pending delayed TX cancelled
            elif t < f.t_end:
                f.aborted = True            # cut off while on air
                self.stats.tx_aborted += 1
            node.tx_frame = None

    def _cmd_tx(self, node: Node, t: float, p: bytes) -> None:
        flags, dx_hi32, frame_len = struct.unpack_from('<BIH', p)
        data = bytes(p[7:7 + frame_len - 2])
        cfg = node.cfg
        self._rx_off(node)                          # half duplex
        if flags & FLAG_DELAYED:
            t_dig = self.true_time(node, (dx_hi32 & 0xFFFFFFFE) << 8, t)
            t_start = t_dig - cfg.shr_s
            if t_start < t - 1e-12:
                self.stats.tx_late_medium += 1
                print(f'[uwb] node {node.idx}: delayed TX {1e6 * (t - t_start):.2f} us late '
                      f'(chip accepted it; config mismatch?)')
                return
        else:
            t_start = t + self.immediate_tx_s
            t_dig = t_start + cfg.shr_s
        tx_stamp = (self.local(node, t_dig) + cfg.tx_ant) & MASK40
        if flags & FLAG_DELAYED:
            tx_stamp = (((dx_hi32 & 0xFFFFFFFE) << 8) + cfg.tx_ant) & MASK40
        self._uid += 1
        f = Frame(self._uid, node.idx, data, frame_len, t_start, t_dig,
                  t_start + cfg.airtime_s(frame_len), tx_stamp)
        node.tx_frame = f
        self._push(t_start, 'tx_start', node.idx, f)

    def _cmd_alarm(self, node: Node, t: float, p: bytes) -> None:
        flags, dw = struct.unpack_from('<BQ', p)
        node.alarm_session += 1
        if flags & FLAG_CANCEL:
            return
        at = max(t, self.true_time(node, dw & MASK40, t))
        self._push(at, 'alarm', node.idx, node.alarm_session)

    def _ev_alarm(self, t: float, n: int, session: int) -> None:
        node = self.nodes[n]
        if node.alarm_session != session:
            return
        self.stats.alarms += 1
        self._deliver(node, t, EVT_ALARM, b'')

    def _cmd_rxen(self, node: Node, t: float, p: bytes) -> None:
        flags, dx_hi32, timeout_uus = struct.unpack_from('<BIH', p)
        if node.tx_frame is not None and not node.tx_frame.aborted and t < node.tx_frame.t_end:
            print(f'[uwb] node {node.idx}: RX enabled while transmitting, ignored')
            return
        self._rx_off(node)
        on = t
        if flags & FLAG_DELAYED:
            on = max(t, self.true_time(node, (dx_hi32 & 0xFFFFFFFE) << 8, t))
        node.rx_on = True
        node.rx_on_time = on
        session = node.rx_session
        if timeout_uus:
            node.rx_timeout_at = on + timeout_uus * UUS_S
            self._push(node.rx_timeout_at, 'rx_timeout', node.idx, session)

    # ------------------------------------------------------------ events
    def _deliver(self, node: Node, t: float, kind: int, body: bytes) -> None:
        self.stats.events += 1
        payload = struct.pack('<QB', self.local(node, t), kind) + body
        out = self.sim.device_event(node.idx, payload)
        if out:
            self.on_output(node.idx, t, out)

    def _ev_tx_start(self, t: float, src: int, f: Frame) -> None:
        if f.aborted:
            return
        self.stats.frames += 1
        sender = self.nodes[src]
        p_tx = self.antenna_pos(src, f.t_dig)
        # True emission of the RMARKER at the antenna: digital RMARKER + true TX
        # antenna delay (configured + error).  The reported TX stamp is the
        # programmed time + configured delay, i.e. exact when the error is 0.
        t_ant = f.t_dig + (sender.cfg.tx_ant + sender.tx_delay_err) / TICKS_PER_S
        self._emit({'ev': 'tx', 't': f.t_dig, 'node': src, 'uid': f.uid, 'len': f.frame_len,
                    'type': self._ftype(f.data), 't_start': f.t_start, 't_end': f.t_end,
                    'tx_stamp': f.tx_stamp, **({'data': f.data.hex()} if self._trace_frames else {})})
        self._push(f.t_end, 'tx_done', src, f)
        for r, rnode in enumerate(self.nodes):
            if r == src:
                continue
            d = float(np.linalg.norm(self.antenna_pos(r, f.t_dig) - p_tx))
            tof = d / self.c_prop
            # Digital RMARKER at the receiver: arrival + true RX antenna delay;
            # the reported RX stamp subtracts the configured delay again.
            t_rm = t_ant + tof + (rnode.cfg.rx_ant + rnode.rx_delay_err) / TICKS_PER_S
            rec = self._sample_reception(f, sender, rnode, d, t_rm)
            self._receptions[r].append(rec)
            t_lock = t_rm - rnode.cfg.sfd_s - self.acq_symbols * symbol_s(sender.cfg.prf)
            self._push(t_lock, 'rx_lock', r, rec)

    def _sample_reception(self, f: Frame, s: Node, r: Node, d: float, t_rm: float) -> Reception:
        model = self._model(r.cfg if r.cfg.configured else s.cfg)
        if self.ideal:
            rsl_mean = model.mean_rsl_dbm(d)
            rsl = rsl_mean
        else:
            rsl_mean = model.mean_rsl_dbm(d) - self.channel.shadowing_db(s.idx, r.idx, f.t_dig)
            rsl = rsl_mean
            if model.fading_std_db > 0.0:
                rsl -= float(self.rng.normal(0.0, model.fading_std_db))
            if model.deep_fade_probability > 0.0 and self.rng.random() < model.deep_fade_probability:
                rsl -= model.deep_fade_db
        lost = False
        if not self.lossless:
            per = model.packet_error_rate(rsl)
            lost = per >= 1.0 or (per > 0.0 and self.rng.random() < per)
        injected = False
        p_inj = self.frame_loss.get(self._ftype(f.data), 0.0)
        if p_inj > 0.0 and self._loss_rng.random() < p_inj:
            injected = True
        err_m = 0.0
        if not self.ideal:
            err_m = float(self.rng.normal(0.0, model.noise_std_m(rsl_mean) * self.noise_scale))
            if model.rsl_bias == 'aps011':
                err_m += self.ul.aps011_bias_m(rsl_mean)
            elif model.rsl_bias == 'aps011_corrected':
                est = rsl_mean + float(self.rng.normal(0.0, model.rsl_estimate_std_db))
                err_m += self.ul.aps011_bias_m(rsl_mean) - self.ul.aps011_bias_m(est)
            if model.outlier_probability > 0.0 and self.rng.random() < model.outlier_probability / 3.0:
                err_m += 2.0 * float(self.rng.uniform(model.outlier_min_m, model.outlier_max_m))
        t_start = t_rm - s.cfg.shr_s
        rec = Reception(f, r.idx, t_start, t_rm, t_start + s.cfg.airtime_s(f.frame_len),
                        rsl, rsl_mean, d, lost, err_m / self.c_prop)
        rec.injected = injected
        return rec

    def _ev_rx_lock(self, t: float, r: int, rec: Reception) -> None:
        node = self.nodes[r]
        self.stats.receptions += 1
        if rec.frame.aborted:
            return
        if not node.rx_on or node.rx_on_time > t or t >= node.rx_timeout_at:
            self.stats.not_listening += 1
            self._emit({'ev': 'rx_miss', 't': t, 'node': r, 'uid': rec.frame.uid, 'why': 'not_listening'})
            return
        if node.locked is not None:
            self.stats.busy += 1
            self._emit({'ev': 'rx_miss', 't': t, 'node': r, 'uid': rec.frame.uid, 'why': 'busy'})
            return
        if getattr(rec, 'injected', False):
            self.stats.injected += 1
            self._emit({'ev': 'rx_miss', 't': t, 'node': r, 'uid': rec.frame.uid, 'why': 'injected',
                        'type': self._ftype(rec.frame.data)})
            return
        if rec.lost:
            self.stats.lost_link += 1
            self._emit({'ev': 'rx_miss', 't': t, 'node': r, 'uid': rec.frame.uid, 'why': 'link',
                        'rsl': rec.rsl_dbm, 'd': rec.distance_m})
            return
        node.locked = rec
        self._push(rec.t_end, 'rx_end', r, rec, node.rx_session)

    def _ev_rx_end(self, t: float, r: int, rec: Reception, session: int) -> None:
        node = self.nodes[r]
        if node.rx_session != session or node.locked is not rec:
            return                                   # turned off / timed out meanwhile
        self._rx_off(node)
        self._prune(r, t)
        if rec.frame.aborted:
            status = SYS_STATUS_RXPRD | SYS_STATUS_RXSFDD | SYS_STATUS_RXPHD | SYS_STATUS_RXFCE
            self._deliver(node, t, EVT_RX_ERR, struct.pack('<I', status))
            return
        for other in self._receptions[r]:
            if other is rec or other.frame.aborted:
                continue
            if other.t_start < rec.t_end and rec.t_start < other.t_end \
                    and other.rsl_dbm > rec.rsl_dbm - self.capture_db:
                self.stats.collisions += 1
                self._emit({'ev': 'rx_collision', 't': t, 'node': r, 'uid': rec.frame.uid,
                            'with': other.frame.uid})
                status = SYS_STATUS_RXPRD | SYS_STATUS_RXSFDD | SYS_STATUS_RXPHD | SYS_STATUS_RXFCE
                self._deliver(node, t, EVT_RX_ERR, struct.pack('<I', status))
                return
        if not self._filter_accepts(node.cfg, rec.frame.data):
            self.stats.filtered += 1
            status = SYS_STATUS_RXPRD | SYS_STATUS_RXSFDD | SYS_STATUS_RXPHD | SYS_STATUS_AFFREJ
            self._deliver(node, t, EVT_RX_ERR, struct.pack('<I', status))
            return
        cfg = node.cfg
        stamp = (self.local(node, rec.t_rmarker + rec.error_s) - cfg.rx_ant) & MASK40
        self.stats.rx_ok += 1
        self._emit({'ev': 'rx', 't': rec.t_rmarker, 'node': r, 'uid': rec.frame.uid, 'src': rec.frame.src,
                    'type': self._ftype(rec.frame.data),
                    'd': rec.distance_m, 'rsl': rec.rsl_mean_dbm, 'err_m': rec.error_s * self.c_prop,
                    'rx_stamp': stamp})
        fcs = self._fcs(rec.frame.data)
        body = (struct.pack('<QH', stamp, rec.frame.frame_len) + rec.frame.data + fcs
                + struct.pack('<ffH', rec.rsl_mean_dbm, rec.rsl_mean_dbm - 3.0, max(cfg.plen - 24, 1)))
        self._deliver(node, t, EVT_RX_OK, body)

    def _ev_tx_done(self, t: float, src: int, f: Frame) -> None:
        node = self.nodes[src]
        if f.aborted:
            return
        if node.tx_frame is f:
            node.tx_frame = None
        self._deliver(node, t, EVT_TX_DONE, struct.pack('<Q', f.tx_stamp))

    def _ev_rx_timeout(self, t: float, r: int, session: int) -> None:
        node = self.nodes[r]
        if node.rx_session != session or not node.rx_on:
            return
        if node.locked is not None:
            if not self.timeout_aborts:
                return                               # let the frame finish
            self.stats.aborted_by_timeout += 1
        self.stats.rx_timeouts += 1
        self._rx_off(node)
        self._emit({'ev': 'rx_timeout', 't': t, 'node': r})
        self._deliver(node, t, EVT_RX_TO, b'')

    # ----------------------------------------------------------- helpers
    def _prune(self, r: int, t: float) -> None:
        self._receptions[r] = [x for x in self._receptions[r] if x.t_end > t - 0.01]

    @staticmethod
    def _ftype(data: bytes) -> str:
        """First payload byte of an 802.15.4 data frame with short addresses."""
        if len(data) > 9 and (data[0] & 0x7) == 1:
            c = data[9]
            return chr(c) if 32 < c < 127 else f'0x{c:02x}'
        return '?'

    @staticmethod
    def _filter_accepts(cfg: RadioConfig, data: bytes) -> bool:
        if not cfg.frame_filter:
            return True
        if len(data) < 3:
            return False
        fc = data[0] | (data[1] << 8)
        ftype = fc & 0x7
        if not cfg.frame_filter & FF_TYPE_BIT.get(ftype, FF_RESERVED):
            return False
        dst_mode = (fc >> 10) & 0x3
        if dst_mode == 2:
            if len(data) < 7:
                return False
            pan = data[3] | (data[4] << 8)
            dst = data[5] | (data[6] << 8)
            return pan in (cfg.pan_id, 0xFFFF) and dst in (cfg.addr16, 0xFFFF)
        return dst_mode == 0 and ftype == 0           # beacons without destination

    @staticmethod
    def _fcs(data: bytes) -> bytes:
        """IEEE 802.15.4 FCS (CRC-16/KERMIT)."""
        crc = 0
        for b in data:
            crc ^= b
            for _ in range(8):
                crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
        return struct.pack('<H', crc)
