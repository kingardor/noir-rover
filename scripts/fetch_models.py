"""Download the model files Noir runs locally, into `models/` (git-ignored).

    uv run python scripts/fetch_models.py            # everything missing
    uv run python scripts/fetch_models.py --force    # download again

Each entry in DOWNLOADS is one file: where it comes from, its SHA-256, and what it is for.
Add new ones to the list (the face models go here too). The Ollama models are pulled with
`ollama pull` when the `ollama` command is installed.
"""

from __future__ import annotations

import hashlib
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import httpx

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "models"

DOWNLOADS = [
    {
        "file": "silero_vad.onnx",
        "url": "https://github.com/snakers4/silero-vad/raw/v6.3/src/silero_vad/data/silero_vad.onnx",
        "sha256": "f6f4407b41e05e277e7f5cfd9b9ae957b1dfe763c6076a934734c0b448e09b31",
        "for": "voice detection (hands-free listening)",
    },
]

OLLAMA_MODELS = ["lfm3-omni", "embeddinggemma-2:440m-nvfp4-text-vision"]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def fetch(item: dict, force: bool = False) -> bool:
    target = MODELS / item["file"]
    if target.exists() and not force and sha256(target) == item["sha256"]:
        print(f"ok        {item['file']} ({item['for']})")
        return True
    print(f"download  {item['file']} ({item['for']})")
    MODELS.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=MODELS, delete=False, suffix=".part") as tmp:
        part = Path(tmp.name)
        try:
            with httpx.stream("GET", item["url"], follow_redirects=True, timeout=120) as r:
                r.raise_for_status()
                for chunk in r.iter_bytes():
                    tmp.write(chunk)
        except httpx.HTTPError as e:
            part.unlink(missing_ok=True)
            print(f"failed    {item['file']}: {e}")
            return False
    if sha256(part) != item["sha256"]:
        part.unlink(missing_ok=True)
        print(f"failed    {item['file']}: the download doesn't match its checksum")
        return False
    part.replace(target)
    target.chmod(0o644)
    print(f"saved     {target.relative_to(ROOT)}")
    return True


def pull_ollama() -> bool:
    if shutil.which("ollama") is None:
        print("skipped   Ollama models: the ollama command isn't installed")
        return True
    ok = True
    for name in OLLAMA_MODELS:
        print(f"pull      {name}")
        ok = subprocess.run(["ollama", "pull", name]).returncode == 0 and ok
    return ok


def main(argv: list[str]) -> int:
    force = "--force" in argv
    ok = all([fetch(item, force) for item in DOWNLOADS])
    if "--no-ollama" not in argv:
        ok = pull_ollama() and ok
    print("done" if ok else "some downloads failed")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
