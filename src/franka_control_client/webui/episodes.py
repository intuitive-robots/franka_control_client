from __future__ import annotations

import json
import logging
from pathlib import Path

log = logging.getLogger(__name__)


def lerobot_episodes(root: Path) -> list[dict]:
    """The saved episodes of a LeRobot (v3) dataset, oldest first: {"episode", "frames", "duration_s"}.
    Files that cannot be read (a session killed before finalize()) are skipped."""
    root = Path(root)
    info = root / "meta" / "info.json"
    if not info.exists():
        return []
    import pyarrow.parquet as pq

    fps = json.loads(info.read_text()).get("fps") or 1
    rows = {}
    for f in sorted((root / "meta" / "episodes").glob("chunk-*/file-*.parquet")):
        try:
            t = pq.read_table(f, columns=["episode_index", "length"]).to_pydict()
        except Exception as exc:
            log.warning("skipping %s: %s", f, exc)
            continue
        for i, n in zip(t["episode_index"], t["length"]):
            rows[i] = {"episode": i, "frames": n, "duration_s": round(n / fps, 1)}
    return [rows[i] for i in sorted(rows)]
