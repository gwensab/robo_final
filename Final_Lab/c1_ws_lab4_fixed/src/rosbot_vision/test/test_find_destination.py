import cv2
import numpy as np

from rosbot_vision.findCan import find_can
from rosbot_vision.findDestination import find_destination


def blank():
    return np.full((480, 640, 3), 255, np.uint8)


def test_finds_red_blob():
    img = blank()
    cv2.rectangle(img, (200, 150), (300, 260), (0, 0, 200), -1)  # BGR red
    cx, cy, w, h, area = find_destination(img)
    assert abs(cx - 250) < 3 and abs(cy - 205) < 3


def test_ignores_yellow_and_small_noise():
    img = blank()
    cv2.rectangle(img, (400, 100), (470, 300), (60, 200, 230), -1)  # yellow can
    cv2.rectangle(img, (10, 10), (20, 20), (0, 0, 200), -1)         # tiny red speck
    assert find_destination(img) is None


def test_can_detector_ignores_red():
    img = blank()
    cv2.rectangle(img, (200, 150), (300, 260), (0, 0, 200), -1)
    assert find_can(img) is None
