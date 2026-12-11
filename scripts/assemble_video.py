"""Join recorded segments into one captioned MP4 with title cards between them.

  python scripts/assemble_video.py --out artifacts/video/nacl_sequence.mp4 \
      --segment artifacts/video/sequence_run2 "Part 1: fetch from table B, weigh the salt" \
      --segment artifacts/video/sequence_part2 "Part 2: mix, stir, dump, sink"

Frames recorded while the simulation was paused (same sim time) are dropped. --until TEXT cuts a
segment at the first frame whose caption contains TEXT.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image
import imageio_ffmpeg
from make_video import captioned, card


def frames_of(folder, until=None, after=None):
    meta = json.loads((folder / 'frames.json').read_text())['frames']
    out, last, started = [], None, after is None
    for f in meta:
        if 'error' in f or not (folder / f['frame']).exists(): continue
        text = ' '.join(f.get('caption') or [])
        if not started:
            started = after in text
            if not started: continue
        if until and until in text: break
        t = f.get('sim_time_s')
        if t is None or (last is not None and t <= last + 1e-6): continue
        last = t; out.append(f)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--segment', nargs='+', action='append', required=True,
                    help='FOLDER TITLE [until=TEXT] [after=TEXT]')
    ap.add_argument('--title', action='append', default=[])
    ap.add_argument('--fps', type=int, default=24)
    args = ap.parse_args()
    plan = []
    for seg in args.segment:
        folder, title = Path(seg[0]), seg[1] if len(seg) > 1 else ''
        opts = dict(x.split('=', 1) for x in seg[2:])
        plan.append((folder, title, frames_of(folder, opts.get('until'), opts.get('after'))))
    first = plan[0]
    size0 = captioned(Image.open(first[0] / first[2][0]['frame']).convert('RGB'), [], None).size
    size = (size0[0] // 2 * 2, size0[1] // 2 * 2)
    writer = imageio_ffmpeg.write_frames(str(args.out), size, fps=args.fps, codec='libx264', quality=8, macro_block_size=2)
    writer.send(None)
    if args.title:
        img = np.asarray(card(size, args.title)).tobytes()
        for _ in range(args.fps * 5): writer.send(img)
    total = 0
    for folder, title, frames in plan:
        if title:
            img = np.asarray(card(size, title.split('|'))).tobytes()
            for _ in range(args.fps * 3): writer.send(img)
        for f in frames:
            img = captioned(Image.open(folder / f['frame']).convert('RGB'), f.get('caption') or [], f.get('sim_time_s'))
            writer.send(np.asarray(img.resize(size)).tobytes()); total += 1
        print(folder.name, len(frames), 'frames', f"{frames[0]['sim_time_s']:.0f}-{frames[-1]['sim_time_s']:.0f} s sim" if frames else '')
    writer.close()
    print(f'{args.out}: {total} frames, {total / args.fps / 60:.1f} min')


if __name__ == '__main__':
    main()
