"""Explicit download of Google's versioned Hand Landmarker model."""
from pathlib import Path
import hashlib
import urllib.request
import zipfile


MODEL_URL = 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task'
MODEL_SHA256 = 'fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1'


def download_model(destination):
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix('.download')
    try:
        with urllib.request.urlopen(MODEL_URL, timeout=60) as response, temporary.open('wb') as output:
            size = 0
            while chunk := response.read(1024 * 1024):
                size += len(chunk)
                if size > 30 * 1024 * 1024:
                    raise ValueError('模型下载超过预期大小')
                output.write(chunk)
        with zipfile.ZipFile(temporary) as archive:
            if archive.testzip() is not None or not archive.namelist():
                raise ValueError('模型文件校验失败')
        digest = hashlib.sha256(temporary.read_bytes()).hexdigest()
        if digest != MODEL_SHA256:
            raise ValueError('模型 SHA256 与已验证版本不一致')
        temporary.replace(destination)
        return digest
    finally:
        temporary.unlink(missing_ok=True)
