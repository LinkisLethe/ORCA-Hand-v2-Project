"""Explicit download of Google's versioned Hand Landmarker model."""
from pathlib import Path
import hashlib
import urllib.request
import zipfile


MODEL_URL = 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task'
MODEL_SHA256 = 'fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1'
GESTURE_MODEL_URL = 'https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/1/gesture_recognizer.task'
GESTURE_MODEL_SHA256 = '97952348cf6a6a4915c2ea1496b4b37ebabc50cbbf80571435643c455f2b0482'


def download_model(destination, *, url=MODEL_URL, expected_sha256=MODEL_SHA256):
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix('.download')
    try:
        with urllib.request.urlopen(url, timeout=60) as response, temporary.open('wb') as output:
            size = 0
            while chunk := response.read(1024 * 1024):
                size += len(chunk)
                if size > 30 * 1024 * 1024:
                    raise ValueError('Model download exceeds the expected size')
                output.write(chunk)
        with zipfile.ZipFile(temporary) as archive:
            if archive.testzip() is not None or not archive.namelist():
                raise ValueError('Model integrity check failed')
        digest = hashlib.sha256(temporary.read_bytes()).hexdigest()
        if digest != expected_sha256:
            raise ValueError('Model SHA256 does not match the verified version')
        temporary.replace(destination)
        return digest
    finally:
        temporary.unlink(missing_ok=True)


def download_gesture_model(destination):
    return download_model(destination, url=GESTURE_MODEL_URL, expected_sha256=GESTURE_MODEL_SHA256)
