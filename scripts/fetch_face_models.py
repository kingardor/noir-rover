"""Download the two face models into models/: OpenCV's YuNet (finds faces) and SFace (tells
who they are), from the OpenCV model zoo. About 40 MB together; run once.

    uv run python scripts/fetch_face_models.py
"""

from __future__ import annotations

import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODELS = ROOT / "models"

# Each file, with mirrors tried in order. The GitHub links are Git LFS files that redirect to
# the real download; Hugging Face hosts the same zoo files.
FILES = {
    "face_detection_yunet_2023mar.onnx": [
        "https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx",
        "https://huggingface.co/opencv/face_detection_yunet/resolve/main/face_detection_yunet_2023mar.onnx",
    ],
    "face_recognition_sface_2021dec.onnx": [
        "https://github.com/opencv/opencv_zoo/raw/main/models/face_recognition_sface/face_recognition_sface_2021dec.onnx",
        "https://huggingface.co/opencv/face_recognition_sface/resolve/main/face_recognition_sface_2021dec.onnx",
    ],
}
MIN_BYTES = 100_000  # an LFS pointer or an error page is a few hundred bytes


def fetch(name: str, urls: list[str]) -> bool:
    target = MODELS / name
    if target.exists() and target.stat().st_size >= MIN_BYTES:
        print(f"{name}: already here")
        return True
    for url in urls:
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "noir-rover-setup"})
            with urllib.request.urlopen(req, timeout=60) as resp:
                data = resp.read()
        except Exception as e:  # noqa: BLE001 — try the next mirror
            print(f"{name}: {url} failed ({e})")
            continue
        if len(data) < MIN_BYTES or not data[:1]:
            print(f"{name}: {url} gave {len(data)} bytes, not a model")
            continue
        tmp = target.with_suffix(".part")
        tmp.write_bytes(data)
        tmp.replace(target)
        print(f"{name}: saved, {len(data) / 1e6:.1f} MB")
        return True
    return False


def check() -> bool:
    """Load both with OpenCV, the way faces.py does."""
    try:
        import cv2

        cv2.FaceDetectorYN.create(str(MODELS / "face_detection_yunet_2023mar.onnx"), "", (320, 320))
        cv2.FaceRecognizerSF.create(str(MODELS / "face_recognition_sface_2021dec.onnx"), "")
    except Exception as e:  # noqa: BLE001
        print(f"The models downloaded but OpenCV could not load them: {e}")
        return False
    print("Both face models load.")
    return True


def main() -> int:
    MODELS.mkdir(exist_ok=True)
    ok = all([fetch(name, urls) for name, urls in FILES.items()])
    if not ok:
        print("Could not download every face model. Without them Noir finds no faces.")
        return 1
    return 0 if check() else 1


if __name__ == "__main__":
    sys.exit(main())
