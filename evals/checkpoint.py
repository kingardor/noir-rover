"""Durable observations from a single evaluation. Resumes use the original settings."""

from __future__ import annotations

import fcntl
import hashlib
import json
import sqlite3
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def inputs(brain, judge_model: str | None) -> dict:
    """Pin the code, prompts, fixtures, native models, dependencies and Ollama model tags."""
    digest = hashlib.sha256()
    for glob in ("src/**/*.py", "evals/*.py", "prompts/*", "models/*.onnx", "evals/fixtures/*.jpg",
                 "tests/brain/fixtures/*.wav", "uv.lock"):
        for path in sorted(ROOT.glob(glob)):
            digest.update(str(path.relative_to(ROOT)).encode() + b"\0")
            digest.update(hashlib.sha256(path.read_bytes()).digest())
    installed = {m.model: m.digest for m in brain.client.list().models}
    models = [brain.model, brain.embed_model] + ([judge_model] if judge_model else [])
    return {"source": digest.hexdigest(), "host": brain.host,
            "models": {m: installed.get(m) or installed.get(m + ":latest") for m in models}}


class Checkpoint:
    def __init__(self, db):
        self.db = db

    def put(self, section, key, value):
        with self.db:
            self.db.execute("INSERT OR REPLACE INTO records VALUES (?, ?, ?)",
                            (section, key, json.dumps(value, default=str)))

    def get(self, section, key):
        row = self.db.execute("SELECT value FROM records WHERE section=? AND id=?", (section, key)).fetchone()
        return json.loads(row[0]) if row else None


@contextmanager
def open_checkpoint(out: Path, resume: Path | None):
    out.mkdir(parents=True, exist_ok=True)
    # Keep a separate run per invocation. Only one process can resume the same file at once.
    if resume:
        path = resume.resolve(strict=True)
    else:
        with tempfile.NamedTemporaryFile(prefix=time.strftime("pending-%Y%m%d-%H%M%S-"),
                                         suffix=".sqlite", dir=out, delete=False) as created:
            path = Path(created.name)
    # SQLite uses its own locks on the database file. Keep the evaluator lock on a sidecar.
    lock_path = path.with_suffix(".lock")
    with lock_path.open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        db = sqlite3.connect(path)
        try:
            if not resume:
                db.execute("CREATE TABLE records (section TEXT, id TEXT, value TEXT, PRIMARY KEY (section,id))")
            yield path, Checkpoint(db)
        finally:
            db.close()
            if not path.exists():
                lock_path.unlink(missing_ok=True)
