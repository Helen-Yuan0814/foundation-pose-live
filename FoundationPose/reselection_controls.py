"""Clickable, per-object manual recovery controls for a camera preview."""
import cv2
import numpy as np


class ReselectionControls:
    def __init__(self, object_ids, keyboard=False):
        self.object_ids = tuple(object_ids)
        self.keyboard = keyboard
        self.pending = set()
        self.buttons = []

    def request(self, object_ids=None):
        requested = self.object_ids if object_ids is None else tuple(object_ids)
        if any(oid not in self.object_ids for oid in requested):
            raise ValueError('Reselection must target an object in this camera')
        self.pending.update(requested)

    def take(self):
        selected = tuple(oid for oid in self.object_ids if oid in self.pending)
        self.pending.clear()
        return selected

    def handle_key(self, key):
        if not self.keyboard:
            return False
        if key in (ord('r'), ord('R')):
            self.request()
            return True
        for index, letter in enumerate('as'):
            if key in (ord(letter), ord(letter.upper())) and index < len(self.object_ids):
                self.request([self.object_ids[index]])
                return True
        return False

    def on_mouse(self, event, x, y, flags, param):
        # Queue only: CUDA registration and mask dialogs run in the main loop.
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        for (left, top, right, bottom), targets in self.buttons:
            if left <= x < right and top <= y < bottom:
                self.request(targets)
                break

    def draw(self, rgb):
        """Append controls below the image; never change camera pixels or K."""
        height, width = rgb.shape[:2]
        font, scale = cv2.FONT_HERSHEY_SIMPLEX, .5
        actions = []
        for index, oid in enumerate(self.object_ids):
            shortcut = f' [{"AS"[index]}]' if self.keyboard and index < 2 else ''
            actions.append((f'Reselect {oid}{shortcut}', (oid,)))
        actions.append(('Reselect all' + (' [R]' if self.keyboard else ''), self.object_ids))
        x, y = 10, height + 32
        layout = []
        for label, targets in actions:
            button_width = min(width - 20, cv2.getTextSize(label, font, scale, 1)[0][0] + 24)
            if x > 10 and x + button_width > width - 10:
                x, y = 10, y + 40
            bounds = (x, y, x + button_width, y + 32)
            layout.append((bounds, targets, label))
            x += button_width + 10
        canvas = np.full((y + 42, width, 3), 28, dtype=rgb.dtype)
        canvas[:height] = rgb
        caption = ('Reselection queued; waiting for the other dialog to close'
                   if self.pending else 'Wrong tracking? Click a pen below to reselect it')
        cv2.putText(canvas, caption, (10, height + 21), font, scale,
                    (235, 235, 235), 1, cv2.LINE_AA)
        self.buttons = []
        for bounds, targets, label in layout:
            left, top, right, bottom = bounds
            color = (100, 76, 30) if self.pending.intersection(targets) else (55, 55, 55)
            cv2.rectangle(canvas, (left, top), (right - 1, bottom - 1), color, -1)
            cv2.rectangle(canvas, (left, top), (right - 1, bottom - 1), (140, 140, 140), 1)
            cv2.putText(canvas, label, (left + 10, top + 22), font, scale,
                        (255, 255, 255), 1, cv2.LINE_AA)
            self.buttons.append((bounds, targets))
        return canvas
