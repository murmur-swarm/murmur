"""cflib smoke test: take off to 0.5 m, hover, land; print estimated height.

Usage: python3 smoke_flight.py [uri]   (default udp://127.0.0.1:19850)
Works in free-running and in real-time lockstep mode.
"""
import sys
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

uri = sys.argv[1] if len(sys.argv) > 1 else 'udp://127.0.0.1:19850'
cflib.crtp.init_drivers()
samples = []
with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='/tmp/cfcache')) as scf:
    cf = scf.cf
    lc = LogConfig(name='z', period_in_ms=100)
    lc.add_variable('stateEstimate.z', 'float')
    lc.data_received_cb.add_callback(
        lambda ts, d, _: samples.append((time.time(), d['stateEstimate.z'])))
    cf.log.add_config(lc)
    lc.start()
    cf.platform.send_arming_request(True)
    time.sleep(1.0)
    hl = cf.high_level_commander
    t0 = time.time()
    hl.takeoff(0.5, 2.0)
    time.sleep(5.0)
    hover = [z for t, z in samples if 3.0 < t - t0 < 5.0]
    hl.land(0.0, 2.0)
    time.sleep(3.0)
    hl.stop()
    lc.stop()
print(f"samples={len(samples)} hover_mean={sum(hover) / max(len(hover), 1):.3f} m "
      f"final={samples[-1][1] if samples else float('nan'):.3f} m")
