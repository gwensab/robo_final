import cv2
import numpy as np

# OpenCV hue runs 0-179, so yellow is roughly 20-35. These are starting values:
# tune them against the photos in test/reference_images using tools/tune_can.py.
CAN_HSV_RANGES = [((15, 40, 100), (35, 255, 255))]


def can_mask(bgr, ranges=CAN_HSV_RANGES):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in ranges:
        mask |= cv2.inRange(hsv, np.array(lower), np.array(upper))

    # open removes speckle; the larger close bridges glare and printed logos on the can
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    return mask


def find_can(bgr, minArea=400, minAspect=0.0, ranges=CAN_HSV_RANGES):
    """Find the most can-like yellow blob.

    Returns (cx, cy, w, h, area) in pixels, or None. cx, cy is the centre of the
    bounding box, which is a more stable grasp target than the centroid when
    glare punches holes in the mask. minAspect is the smallest h/w to accept:
    leave it at 0 when the camera looks down at the can, use ~1.2 when the can
    stands upright and the camera looks at it from the side.
    """
    mask = can_mask(bgr, ranges)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best = None
    bestArea = 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if area < minArea:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if h / w < minAspect:
            continue
        if area > bestArea:
            best, bestArea = (x + w / 2.0, y + h / 2.0, w, h, area), area

    return best
