from rosbot_vision.findCan import find_can

# Red wraps around the ends of OpenCV's 0-179 hue scale, so it needs two ranges.
# Saturation floor is high on purpose: skin, wood and tan floors sit at red-orange
# hues with lower saturation. Tune against photos with tools/tune_can.py dest.
DEST_HSV_RANGES = [((0, 130, 70), (10, 255, 255)),
                   ((170, 130, 70), (179, 255, 255))]


def find_destination(bgr, minArea=800, ranges=DEST_HSV_RANGES):
    """Find the biggest red blob (the glove).

    Returns (cx, cy, w, h, area) in pixels, or None. No aspect filter: a glove
    can lie flat, hang, or be held up, so its shape isn't predictable. The
    centre of the bounding box is returned, as for the can.
    """
    return find_can(bgr, minArea=minArea, minAspect=0.0, ranges=ranges)
