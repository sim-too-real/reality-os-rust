#!/usr/bin/env python3
"""Create the frozen PushT missing-action Parquet perturbation."""

import hashlib
import sys
from pathlib import Path

import pyarrow
import pyarrow.parquet as pq

SOURCE_SHA256 = "9abc0431f12d10c33b5b37b1bf1e6e557c8ae1c8c29fb86658969e48fcbbbf01"
MUTATED_SHA256 = "afbd4ed4fa0d27cb4e7b8d5aa42a20c0fa9de462ef5380562243bb0712061c94"


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(64 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main() -> int:
    if len(sys.argv) != 3:
        raise SystemExit("usage: mutate_missing_action.py SOURCE.parquet OUTPUT.parquet")
    if pyarrow.__version__ != "25.0.1":
        raise SystemExit(f"expected pyarrow 25.0.1, got {pyarrow.__version__}")
    source_path = Path(sys.argv[1]).resolve()
    output_path = Path(sys.argv[2]).resolve()
    if source_path == output_path:
        raise SystemExit("source and output paths must differ")
    if output_path.exists():
        raise SystemExit(f"output already exists: {output_path}")
    if sha256_file(source_path) != SOURCE_SHA256:
        raise SystemExit("source Parquet SHA-256 does not match the frozen PushT shard")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    table = pq.read_table(source_path)
    if "action" not in table.column_names:
        raise SystemExit("source Parquet file has no action column to remove")
    pq.write_table(table.drop(["action"]), output_path, compression="snappy")
    if sha256_file(output_path) != MUTATED_SHA256:
        output_path.unlink()
        raise SystemExit("mutation output SHA-256 does not match the frozen controlled case")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
