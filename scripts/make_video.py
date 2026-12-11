"""Encode recorded viewport frames (artifacts/video/<run>/) into a captioned MP4.

Each frame gets a caption bar with the experiment status text that was on screen when it was
captured, plus the simulation time. Optional title cards go at the start.
  python scripts/make_video.py artifacts/video/<run> --title "NaCl solution: physical stages"
"""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import imageio_ffmpeg


def font(size):
    for name in ('arial.ttf', 'DejaVuSans.ttf', 'segoeui.ttf'):
        try: return ImageFont.truetype(name, size)
        except OSError: pass
    return ImageFont.load_default()


def card(size, lines):
    img = Image.new('RGB', size, (18, 22, 30)); d = ImageDraw.Draw(img)
    big, small = font(size[1] // 16), font(size[1] // 30)
    y = size[1] // 3
    for i, text in enumerate(lines):
        f = big if i == 0 else small
        w = d.textlength(text, font=f)
        d.text(((size[0] - w) / 2, y), text, font=f, fill=(235, 235, 235)); y += int(f.size * 1.6)
    return img


def captioned(img, caption, sim_time):
    w, h = img.size; bar = max(60, h // 9)
    out = Image.new('RGB', (w, h + bar), (12, 14, 18)); out.paste(img, (0, 0))
    d = ImageDraw.Draw(out); f = font(bar // 3); fs = font(bar // 4)
    d.text((14, h + 6), caption[0] if caption else '', font=f, fill=(255, 255, 255))
    if len(caption) > 1: d.text((14, h + 8 + f.size), caption[1], font=fs, fill=(190, 200, 210))
    if sim_time is not None:
        t = f'sim t = {sim_time:6.1f} s'
        d.text((w - d.textlength(t, font=fs) - 14, h + 6), t, font=fs, fill=(150, 160, 170))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('folder', type=Path)
    ap.add_argument('--out', type=Path)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--stride', type=int, default=1, help='use every Nth recorded frame (speeds the video up)')
    ap.add_argument('--title', action='append', default=[], help='title-card line (repeatable)')
    args = ap.parse_args()
    meta = json.loads((args.folder / 'frames.json').read_text())
    frames = [f for f in meta['frames'] if 'error' not in f and (args.folder / f['frame']).exists()][::args.stride]
    if not frames: raise SystemExit('no frames recorded')
    first = captioned(Image.open(args.folder / frames[0]['frame']).convert('RGB'), [], None)
    size = (first.size[0] // 2 * 2, first.size[1] // 2 * 2)
    out = args.out or args.folder.with_suffix('.mp4')
    writer = imageio_ffmpeg.write_frames(str(out), size, fps=args.fps, codec='libx264', quality=8,
                                         macro_block_size=2)
    writer.send(None)
    if args.title:
        title = np.asarray(card(size, args.title))
        for _ in range(args.fps * 4): writer.send(title.tobytes())
    for f in frames:
        img = captioned(Image.open(args.folder / f['frame']).convert('RGB'), f.get('caption') or [], f.get('sim_time_s'))
        writer.send(np.asarray(img.resize(size)).tobytes())
    writer.close()
    span = frames[-1]['sim_time_s'] - frames[0]['sim_time_s']
    print(f'{out}: {len(frames)} frames, {len(frames) / args.fps:.0f} s of video for {span:.0f} s of simulation')


if __name__ == '__main__':
    main()
