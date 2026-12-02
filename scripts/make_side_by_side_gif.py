"""Put the BC, BC + SAC and scratch-SAC GIFs next to each other, frame by frame.

The three input GIFs come from `robobutler.evaluation.evaluate --generate-gif
--num-episodes 1 --seed 900052`, renamed to bc.gif, bc_sac.gif and scratch_sac.gif.
The frame numbers below are the release steps of held-out start 900052, taken from
the held-out evaluation of the seed 3 pipeline. Change them for another start.

    python scripts/make_side_by_side_gif.py --media-dir out/media \
        --output results/media/policies_side_by_side.gif
"""

import argparse
from pathlib import Path

from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont, ImageSequence

PANELS = (                       # file, label, frame where the can is released for good
    ("bc", "BC", 134),
    ("bc_sac", "BC + SAC", 97),
    ("scratch_sac", "SAC from scratch (400k steps)", None),
)
FREEZE = {"bc_sac": 108}         # hold the frame once the arm only hovers above the bin
END = 147                        # BC has released the can and backed off
SCALE = 0.75
CROP = (0, 0, 384, 320)          # drop the empty floor at the bottom
GAP, STRIP = 6, 46
INK, OK = (31, 35, 40), (23, 105, 110)


def font(weight, size):
    return ImageFont.truetype(font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans", weight=weight)), size)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--media-dir", type=Path, default=Path("out/media"))
    parser.add_argument("--output", type=Path, default=Path("results/media/policies_side_by_side.gif"))
    args = parser.parse_args()

    frames = {name: [f.convert("RGB").copy() for f in ImageSequence.Iterator(Image.open(args.media_dir / f"{name}.gif"))]
              for name, _, _ in PANELS}
    if len({len(v) for v in frames.values()}) != 1:
        raise ValueError("The three GIFs must have the same number of frames.")
    bold, small = font("bold", 15), font("normal", 13)
    pw, ph = int((CROP[2] - CROP[0]) * SCALE), int((CROP[3] - CROP[1]) * SCALE)
    width = len(PANELS) * pw + (len(PANELS) - 1) * GAP

    def compose(i):
        canvas = Image.new("RGB", (width, STRIP + ph), "white")
        draw = ImageDraw.Draw(canvas)
        for k, (name, label, placed_at) in enumerate(PANELS):
            panel = frames[name][min(i, FREEZE.get(name, i))].crop(CROP).resize((pw, ph), Image.LANCZOS)
            x = k * (pw + GAP)
            canvas.paste(panel, (x, STRIP))
            draw.text((x + pw // 2, 4), label, font=bold, fill=INK, anchor="ma")
            if placed_at is not None and i >= placed_at:
                draw.text((x + pw // 2, 25), "placed", font=small, fill=OK, anchor="ma")
        return canvas

    sequence = [compose(i) for i in range(END)]
    # One palette for all frames keeps the colors from flickering.
    picks = sequence[::max(1, len(sequence) // 10)] + [sequence[-1]]
    mosaic = Image.new("RGB", (width, (STRIP + ph) * len(picks)))
    for k, frame in enumerate(picks):
        mosaic.paste(frame, (0, k * (STRIP + ph)))
    palette = mosaic.quantize(colors=255, method=Image.Quantize.MAXCOVERAGE)
    quantized = [frame.quantize(palette=palette, dither=Image.Dither.NONE) for frame in sequence]
    # Make the label strip pure white so it blends into the page.
    white = quantized[0].getpixel((2, 2))
    for frame in quantized:
        entries = frame.getpalette()
        entries[3 * white:3 * white + 3] = [255, 255, 255]
        frame.putpalette(entries)
    durations = [50] * len(quantized)
    durations[-1] = 1500
    args.output.parent.mkdir(parents=True, exist_ok=True)
    quantized[0].save(args.output, save_all=True, append_images=quantized[1:], duration=durations, loop=0,
                      optimize=True, disposal=1)
    print(f"Wrote {args.output} ({args.output.stat().st_size / 1e6:.1f} MB, {len(quantized)} frames)")


if __name__ == "__main__":
    main()
