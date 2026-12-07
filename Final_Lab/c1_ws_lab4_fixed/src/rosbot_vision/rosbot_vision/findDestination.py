from rosbot_vision.findCan import find_can

# Bright green on OpenCV's 0-179 hue scale. The saturation floor keeps out dull
# greens and grey backgrounds; the hue floor stays clear of the yellow can (15-35).
# Tune against photos with tools/tune_can.py dest.
DEST_HSV_RANGES = [((40, 100, 70), (85, 255, 255))]


def find_destination(bgr, minArea=800, ranges=DEST_HSV_RANGES):
    """Find the biggest bright green blob (the glove).

    Returns (cx, cy, w, h, area) in pixels, or None. No aspect filter: the glove
    is on a raised hand, so its shape isn't predictable. The
    centre of the bounding box is returned, as for the can.
    """
    return find_can(bgr, minArea=minArea, minAspect=0.0, ranges=ranges)
