"""Link-budget tables of the physical UWB link model (no simulation).

Prints, for every radio setting of ``simulator/core/uwb_link.py``:

* received level, margin, packet error rate, range noise std and APS011 bias
  versus distance (mean channel, no shadowing or fading);
* the distance at which the margin falls to 10 / 5 / 0 dB;
* the TDMA cycle and per-pair update rate for N = 3..12 (timing preset
  "radio"), next to the radio-anchored and firmware presets.

Usage:
    python -m simulator.experiments.link_budget
    python -m simulator.experiments.link_budget --markdown out.md
"""

from __future__ import annotations

import argparse
from pathlib import Path

from simulator.core.uwb_link import RADIO_SETTINGS, LinkModel, aps011_bias_m
from simulator.core.uwb_protocol import ProtocolTiming

DISTANCES_M = (1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 20.0, 30.0, 50.0)
SWARM_SIZES = (3, 4, 5, 6, 8, 10, 12)


def link_table(model: LinkModel) -> list[str]:
    lines = [
        "| d (m) | RSL (dBm) | margin (dB) | PER | noise std (cm) | APS011 bias (cm) |",
        "|---|---|---|---|---|---|",
    ]
    for d in DISTANCES_M:
        rsl = model.mean_rsl_dbm(d)
        per = model.packet_error_rate(rsl)
        lines.append(
            f"| {d:g} | {rsl:.1f} | {model.margin_db(rsl):.1f} | {per:.1e} | "
            f"{100 * model.noise_std_m(rsl):.1f} | {100 * aps011_bias_m(rsl):+.1f} |"
        )
    return lines


def report() -> str:
    out: list[str] = ["# UWB link budget (mean channel)", ""]
    base = LinkModel()
    out.append(
        f"P_TX {base.tx_power_dbm} dBm, PL0 {base.path_loss_1m_db} dB, n {base.path_loss_exponent}, "
        f"noise floor {100 * base.noise_floor_m:g} cm, {100 * base.noise_at_sensitivity_m:g} cm at sensitivity. "
        f"Shadowing ({base.shadowing_std_db} dB) and fading ({base.fading_std_db} dB per frame) "
        "are added in the simulation."
    )
    out.append("")
    out.append("## Range limits")
    out.append("")
    out.append("| setting | sensitivity (dBm) | frame 20 B (ms) | d at 10 dB (m) | d at 5 dB (m) | d at 0 dB (m) |")
    out.append("|---|---|---|---|---|---|")
    for setting in RADIO_SETTINGS.values():
        m = LinkModel(radio=setting)
        out.append(
            f"| {setting.name} | {setting.sensitivity_dbm:g} | {1000 * setting.airtime_s(20):.2f} | "
            f"{m.range_for_margin_m(10):.1f} | {m.range_for_margin_m(5):.1f} | {m.range_for_margin_m(0):.1f} |"
        )
    out.append("")
    out.append("## Cycle time (ms) / per-pair update rate (Hz)")
    out.append("")
    out.append("| timing | " + " | ".join(f"N={n}" for n in SWARM_SIZES) + " |")
    out.append("|---|" + "---|" * len(SWARM_SIZES))
    rows = [("firmware", lambda n: ProtocolTiming.firmware(n)),
            ("anchored", lambda n: ProtocolTiming.radio_anchored(n))]
    rows += [(f"radio {s.name}", (lambda s: (lambda n: ProtocolTiming.radio(n, s)))(s))
             for s in RADIO_SETTINGS.values()]
    for name, make in rows:
        cells = []
        for n in SWARM_SIZES:
            cycle = make(n).cycle_s
            cells.append(f"{1000 * cycle:.0f} / {1 / cycle:.1f}")
        out.append(f"| {name} | " + " | ".join(cells) + " |")
    for setting in RADIO_SETTINGS.values():
        out.append("")
        out.append(f"## {setting.name} ({setting.sensitivity_source})")
        out.append("")
        out.extend(link_table(LinkModel(radio=setting)))
    return "\n".join(out) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--markdown", type=Path, default=None, help="also write the tables to this file")
    args = parser.parse_args()
    text = report()
    print(text)
    if args.markdown is not None:
        args.markdown.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
