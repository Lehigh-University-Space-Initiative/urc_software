"""USB spectrometer interface for the LUSI Science Module."""

import numpy as np


class Spectrometer:
    def __init__(self, device=0, capture=None, width=800, height=600, fps=30):
        """
        Open the spectrometer's USB camera.

        Uses the same settings as the standalone scripts/Spectrometer.py, which works on the
        Pi: the V4L2 backend (not GStreamer), opened by /dev/video path, at 800x600 and 30 fps.

        Args:
            device: /dev/video number of the camera.
            capture: an already-open capture object (used by tests instead of a real camera).
            width, height, fps: requested camera mode (the camera may pick the nearest one).
        """
        self.closed = False
        self.capture = capture

        if self.capture is None:
            import cv2

            # Opening by path with V4L2 skips OpenCV's GStreamer attempt and the Pi's
            # internal /dev/video10+ nodes being picked by index
            self.capture = cv2.VideoCapture(f"/dev/video{device}", cv2.CAP_V4L2)
            if self.capture.isOpened():
                self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                self.capture.set(cv2.CAP_PROP_FPS, fps)

        if not self.capture.isOpened():
            self.capture.release()
            raise RuntimeError(f"Could not open spectrometer camera {device}")

    def read_intensity(self):
        if self.closed:
            raise RuntimeError("Spectrometer is closed")

        success, frame = self.capture.read()

        if not success or frame is None:
            raise RuntimeError("Failed to read spectrometer frame")

        # Sample the middle three rows, as in the standalone script
        if frame.ndim != 3 or frame.shape[2] != 3 or frame.shape[0] < 3:
            raise RuntimeError("Invalid spectrometer frame")

        import cv2

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        middle = gray.shape[0] // 2

        intensity = gray[middle - 1:middle + 2].mean(axis=0)
        return np.asarray(intensity, dtype=float)

    def close(self):
        if self.closed:
            return

        self.closed = True
        self.capture.release()
