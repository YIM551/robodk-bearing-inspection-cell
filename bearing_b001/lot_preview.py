"""Assemble the three recorded lot destinations into one inspection summary."""

from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageOps

PROJECT = Path(__file__).resolve().parents[1]
if str(PROJECT) not in sys.path:
    sys.path.append(str(PROJECT))
from bearing_cell_edu.preview import _font


def write_lot_card(work, counters):
    work = Path(work)
    sheet = Image.new("RGB", (1100, 520), "#f1f4f3")
    draw = ImageDraw.Draw(sheet)
    ink, secondary = "#152b34", "#435c65"
    draw.text((26, 24), "베어링 검사·출하 결과", font=_font(37, True), fill=ink, anchor="lt")
    totals = (f"투입 {counters['arrived']}개     출하 {counters['shipped']}개     "
              f"불량 격리 {counters['ng']}개")
    draw.text((27, 84), totals, font=_font(23), fill=secondary, anchor="lt")

    panels = (
        ("B001", "B001_pallet.png", "양품 출하", "출하 팔레트", "#19694c"),
        ("B002", "B002_reject.png", "씰 누락", "외관 불량대", "#9a4b1b"),
        ("B003", "B003_reject.png", "재검 진동 초과", "진동 불량대", "#94434c"),
    )
    part_font, decision_font, location_font = _font(25, True), _font(20, True), _font(23)
    for index, (part, filename, decision, location, accent) in enumerate(panels):
        x, width = 26 + index * 354, 340
        draw.rectangle((x, 138, x + width - 1, 494), fill="white")
        draw.rectangle((x, 138, x + width - 1, 142), fill=accent)
        draw.text((x + 14, 159), part, font=part_font, fill=ink, anchor="lt")
        draw.text((x + width - 14, 162), decision, font=decision_font, fill=accent, anchor="rt")
        with Image.open(work / filename) as source:
            view = source.convert("RGB")
            # The recorded viewport looks at the center of the product. Keep nearby
            # pallet boards or the reject stand in view while trimming distant scenery.
            if view.width / view.height > 1.55:
                half_height = view.height * 0.32
                half_width = half_height * width / 222
                cx, cy = view.width / 2, view.height / 2
                view = view.crop((round(cx - half_width), round(cy - half_height),
                                  round(cx + half_width), round(cy + half_height)))
            photo = ImageOps.fit(view, (width, 222), method=Image.Resampling.LANCZOS)
        sheet.paste(photo, (x, 205))
        draw.text((x + 14, 449), location, font=location_font, fill=ink, anchor="lt")
    target = work / "lot_final.png"
    sheet.save(target)
    return target
