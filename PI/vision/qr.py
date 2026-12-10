"""QR decoder without import-time camera or GUI side effects."""
import cv2

MAX_QR_BYTES = 240

class QRDetector:
    def __init__(self):
        self.detector = cv2.QRCodeDetector()

    def detect(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        text, points, _ = self.detector.detectAndDecode(gray)
        if not text:
            text, points, _ = self.detector.detectAndDecode(
                cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray))
        if text and len(text.encode('utf-8')) <= MAX_QR_BYTES:
            return text, points
        return None, points
