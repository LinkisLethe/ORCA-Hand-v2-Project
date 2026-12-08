"""Download the versioned pretrained gesture classifier; no camera or motors."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.vision.assets import download_gesture_model

if __name__ == '__main__':
    print(download_gesture_model(ROOT / '.cache/vision/gesture_recognizer.task'))
