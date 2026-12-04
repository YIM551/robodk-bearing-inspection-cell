"""Make an animated commissioning record from RoboDK viewport captures."""

import io
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from PIL import Image, ImageDraw, ImageFont, ImageOps


def _font(size, bold=False):
    windows = Path(os.environ.get("WINDIR", r"C:\Windows")) / "Fonts"
    paths = [windows / ("malgunbd.ttf" if bold else "malgun.ttf"),
             Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
             Path("/System/Library/Fonts/AppleSDGothicNeo.ttc")]
    for path in paths:
        if path.is_file():
            return ImageFont.truetype(str(path), size)
    raise RuntimeError("Install a Korean-capable font (Malgun Gothic or Noto Sans CJK)")


def _wrap(text, font, width):
    lines = []
    for paragraph in str(text).splitlines():
        line = ""
        for word in paragraph.split():
            candidate = (line + " " + word).lstrip()
            if line and font.getlength(candidate) > width:
                lines.append(line)
                line = ""
            if line:
                line += " "
            for char in word:
                if line and font.getlength(line + char) > width:
                    lines.append(line)
                    line = ""
                line += char
        if line:
            lines.append(line)
    return lines or [""]


def write_preview(records, outfile):
    """Write a looping GIF. Each (caption, image) holds a live PNG path or bytes."""
    records = list(records)
    if not records:
        raise ValueError("At least one RoboDK screenshot is required")
    width, viewport_h = 920, 500
    title_font, counter_font = _font(21, True), _font(15)
    captions = [_wrap(caption, title_font, width - 155) for caption, _ in records]
    line_h = 30
    footer_h = 29 + max(len(lines) for lines in captions) * line_h
    frames = []
    for index, ((_, source), lines) in enumerate(zip(records, captions)):
        stream = io.BytesIO(source) if isinstance(source, (bytes, bytearray, memoryview)) else source
        with Image.open(stream) as original:
            view = ImageOps.contain(original.convert("RGB"), (width, viewport_h),
                                    Image.Resampling.LANCZOS)
        sheet = Image.new("RGB", (width, viewport_h + footer_h), "#18252c")
        sheet.paste(view, ((width - view.width) // 2, (viewport_h - view.height) // 2))
        draw = ImageDraw.Draw(sheet)
        draw.rectangle((0, viewport_h, width, sheet.height), fill="#172b36")
        for line_index, line in enumerate(lines):
            draw.text((22, viewport_h + 12 + line_h * line_index), line,
                      font=title_font, fill="#f4f6f5", anchor="lt")
        draw.text((width - 22, viewport_h + 16), f"{index + 1} / {len(records)}",
                  font=counter_font, fill="#a9c7c8", anchor="rt")
        draw.rectangle((0, sheet.height - 4, width, sheet.height), fill="#355059")
        progress = round(width * (index + 1) / len(records))
        draw.rectangle((0, sheet.height - 4, progress, sheet.height), fill="#63c4b3")
        frames.append(sheet.quantize(colors=256, method=Image.Quantize.MEDIANCUT))
    outfile = Path(outfile)
    outfile.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=outfile.parent, delete=False, suffix=".gif") as holder:
        temp_path = Path(holder.name)
    try:
        durations = [2100] * len(frames)
        durations[-1] = 3200
        frames[0].save(temp_path, format="GIF", save_all=True, append_images=frames[1:],
                       duration=durations, loop=0, disposal=2, optimize=False)
        with Image.open(temp_path) as result:
            if result.n_frames != len(records):
                raise RuntimeError("Scene count changed during GIF encoding")
        temp_path.replace(outfile)
    finally:
        temp_path.unlink(missing_ok=True)
    return outfile
