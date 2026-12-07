"""Run the can detector over a folder of photos and save debug overlays.

    python tools/tune_can.py test/reference_images         # yellow can
    python tools/tune_can.py <folder> dest                 # green glove

For each image this writes <name>_debug.png next to a printout of the detection.
The overlay is the original with the mask tinted green and the detection boxed.
Edit CAN_HSV_RANGES in rosbot_vision/findCan.py until every photo with a can
is boxed and every photo without one reports None.
"""
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rosbot_vision.findCan import can_mask, find_can  # noqa: E402
from rosbot_vision.findDestination import DEST_HSV_RANGES, find_destination  # noqa: E402


def main(folder, target='can'):
    dest = target == 'dest'
    ranges = DEST_HSV_RANGES if dest else None
    out = Path(folder) / 'debug'
    out.mkdir(exist_ok=True)

    for path in sorted(Path(folder).glob('*')):
        if path.suffix.lower() not in ('.jpg', '.jpeg', '.png', '.bmp'):
            continue
        bgr = cv2.imread(str(path))
        if bgr is None:
            print(f'{path.name}: could not read')
            continue

        result = find_destination(bgr) if dest else find_can(bgr)
        print(f'{path.name}: {result}')

        overlay = bgr.copy()
        overlay[(can_mask(bgr, ranges) if dest else can_mask(bgr)) > 0] = (0, 255, 0)
        view = cv2.addWeighted(bgr, 0.5, overlay, 0.5, 0)
        if result is not None:
            cx, cy, w, h, _ = result
            cv2.rectangle(view, (int(cx - w / 2), int(cy - h / 2)),
                          (int(cx + w / 2), int(cy + h / 2)), (0, 0, 255), 2)
        cv2.imwrite(str(out / f'{path.stem}_debug.png'), view)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'test/reference_images',
         sys.argv[2] if len(sys.argv) > 2 else 'can')
