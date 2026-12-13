import json
from pathlib import Path

INPUT_FILE = "mac_schedule.json"
OUTPUT_FILE = "mac_schedule.svg"

COLORS = {
    "Beacon": "#A9D6E5",
    "Ranging": "#FFD6A5",
}

def color_for(label: str) -> str:
    if label.startswith("Ranging"):
        return COLORS["Ranging"]
    return COLORS.get(label, "#DEE2E6")

def render_svg(schedule: dict) -> str:
    title = schedule["title"]
    slot_ms = schedule["slot_ms"]
    channels = schedule["channels"]

    slot_w = 120
    row_h = 60
    label_w = 80
    top_h = 70
    margin = 30

    num_slots = max(len(slots) for slots in channels.values())
    width = margin + label_w + num_slots * slot_w + margin
    height = top_h + len(channels) * row_h + margin

    svg = []

    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">')
    svg.append('<style>')
    svg.append('text { font-family: Calibri, sans-serif; font-size: 14px; }')
    svg.append('.title { font-size: 20px; font-weight: bold; }')
    svg.append('.channel { font-weight: bold; }')
    svg.append('.slot { stroke: #333; stroke-width: 1; rx: 6; }')
    svg.append('.time { font-size: 12px; fill: #555; }')
    svg.append('</style>')

    svg.append(f'<text x="{margin}" y="30" class="title">{title}</text>')

    # Time axis
    for i in range(num_slots + 1):
        x = margin + label_w + i * slot_w
        t = i * slot_ms
        svg.append(f'<text x="{x}" y="55" class="time" text-anchor="middle">{t}ms</text>')
        svg.append(f'<line x1="{x}" y1="62" x2="{x}" y2="{height - margin}" stroke="#AAA" stroke-dasharray="3,3"/>')

    # Rows
    for row_idx, (channel, slots) in enumerate(channels.items()):
        y = top_h + row_idx * row_h

        svg.append(f'<text x="{margin}" y="{y + 35}" class="channel">{channel}</text>')

        for slot_idx, label in enumerate(slots):
            x = margin + label_w + slot_idx * slot_w
            fill = color_for(label)

            svg.append(
                f'<rect x="{x}" y="{y + 3}" width="{slot_w}" height="{row_h - 10}" '
                f'fill="{fill}" class="slot"/>'
            )

            svg.append(
                f'<text x="{x + slot_w / 2}" y="{y + 30}" '
                f'text-anchor="middle" dominant-baseline="middle">{label}</text>'
            )

    svg.append("</svg>")
    return "\n".join(svg)

def main():
    schedule = json.loads(Path(INPUT_FILE).read_text(encoding="utf-8"))
    svg = render_svg(schedule)
    Path(OUTPUT_FILE).write_text(svg, encoding="utf-8")
    print(f"Generated {OUTPUT_FILE}")

if __name__ == "__main__":
    main()