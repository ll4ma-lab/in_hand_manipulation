"""Download the YCB object meshes into this repo, from Hugging Face (ll4ma-lab/ycb-fixed-meshes).

    uv run in-grasp-fetch-ycb                   # all 78 objects, ~670 MB
    uv run in-grasp-fetch-ycb --no-textures     # meshes only, ~140 MB (objects are drawn untextured)
    uv run in-grasp-fetch-ycb --objects 013_apple 011_banana
    uv run in-grasp-fetch-ycb --verify          # re-hash files already downloaded

Files go to <repo>/assets/ycb/<ycb id>/google_16k/ (``paths.YCB_DEFAULT_ROOT``), which .gitignore
keeps out of git. Only the google_16k files in_grasp reads are fetched, from a pinned dataset
revision, and every file is checked against the hash Hugging Face lists for it. Files already present
with the right size are skipped, so a rerun fetches only what is missing. The dataset is CC BY 4.0
(YCB object set, Calli et al. 2015; fixes by the LL4MA lab).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import sys
import threading
import urllib.request
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import quote

from .paths import YCB_DEFAULT_ROOT

REPO_ID = "ll4ma-lab/ycb-fixed-meshes"
REVISION = "8d79bdf3291a2403dc588049e47d0aa054c2c0e0"  # 2026-11-07
MESH_FILES = ("nontextured.stl", "nontextured.ply")  # grasping / collision / SDF; gait2017 reads the .ply
TEXTURE_FILES = ("textured.obj", "textured.mtl", "texture_map.png")  # drawn by the viewers when present
# The dataset's folder name -> the standard YCB id (the one other YCB copies use)
RENAMES = {"005_tomato_soup_can-1": "005_tomato_soup_can"}

_HF = "https://huggingface.co"
_USER_AGENT = "in-grasp-fetch-ycb"


@dataclass(frozen=True)
class RemoteFile:
    path: str  # in the dataset, e.g. 013_apple/google_16k/nontextured.stl
    size: int
    sha256: str | None  # LFS files
    git_sha1: str | None  # files stored in git itself (the .mtl files)

    @property
    def ycb_id(self) -> str:
        folder = self.path.split("/")[0]
        return RENAMES.get(folder, folder)

    @property
    def name(self) -> str:
        return self.path.rsplit("/", 1)[1]

    def dest(self, root: Path) -> Path:
        return root / self.ycb_id / "google_16k" / self.name


def _request(url: str) -> urllib.request.Request:
    headers = {"User-Agent": _USER_AGENT}
    token = os.environ.get("HF_TOKEN")
    if token:
        headers["Authorization"] = f"Bearer {token}"
    return urllib.request.Request(url, headers=headers)


def list_files(revision: str = REVISION) -> list[RemoteFile]:
    """Every file of the dataset at ``revision`` (the tree API pages at 1000 entries)."""
    url = f"{_HF}/api/datasets/{REPO_ID}/tree/{revision}?recursive=true"
    out: list[RemoteFile] = []
    while url:
        with urllib.request.urlopen(_request(url), timeout=60) as r:
            entries = json.load(r)
            link = r.headers.get("Link", "")
        for e in entries:
            if e.get("type") != "file":
                continue
            lfs = e.get("lfs")
            out.append(RemoteFile(e["path"], int(e["size"]), lfs["oid"] if lfs else None,
                                  None if lfs else e.get("oid")))
        m = re.search(r'<([^>]+)>;\s*rel="next"', link)
        url = m.group(1) if m else ""
    return out


def select(files: list[RemoteFile], objects: list[str] | None = None,
           textures: bool = True) -> list[RemoteFile]:
    """The google_16k files in_grasp reads, optionally for some objects only (YCB ids, either name)."""
    names = set(MESH_FILES + (TEXTURE_FILES if textures else ()))
    picked = [f for f in files
              if f.path.count("/") == 2 and f.path.split("/")[1] == "google_16k" and f.name in names]
    if objects:
        wanted = set(objects)
        known = {f.ycb_id for f in picked} | {f.path.split("/")[0] for f in picked}
        unknown = sorted(wanted - known)
        if unknown:
            raise ValueError(f"not in {REPO_ID}: {', '.join(unknown)}")
        picked = [f for f in picked if f.ycb_id in wanted or f.path.split("/")[0] in wanted]
    return sorted(picked, key=lambda f: f.path)


class _Hasher:
    """sha256 for LFS files; git's blob sha1 for the rest."""

    def __init__(self, f: RemoteFile):
        self.f = f
        if f.sha256:
            self.h = hashlib.sha256()
        else:
            self.h = hashlib.sha1()
            self.h.update(f"blob {f.size}\0".encode())

    def update(self, chunk: bytes) -> None:
        self.h.update(chunk)

    def ok(self) -> bool:
        expected = self.f.sha256 or self.f.git_sha1
        return expected is None or self.h.hexdigest() == expected


def verify(f: RemoteFile, path: Path) -> bool:
    if not path.is_file() or path.stat().st_size != f.size:
        return False
    h = _Hasher(f)
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.ok()


def download(f: RemoteFile, root: Path, revision: str = REVISION, progress=None) -> Path:
    """Fetch one file to its place under ``root``, through a .part file; raises on a hash mismatch."""
    dest = f.dest(root)
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(dest.name + ".part")
    url = f"{_HF}/datasets/{REPO_ID}/resolve/{revision}/{quote(f.path)}"
    h = _Hasher(f)
    try:
        with urllib.request.urlopen(_request(url), timeout=120) as r, open(part, "wb") as out:
            for chunk in iter(lambda: r.read(1 << 20), b""):
                out.write(chunk)
                h.update(chunk)
                if progress:
                    progress(len(chunk))
        size = part.stat().st_size
        if size != f.size or not h.ok():
            raise OSError(f"{f.path}: downloaded file doesn't match the dataset's size/hash")
        os.replace(part, dest)
    finally:
        part.unlink(missing_ok=True)
    return dest


def fetch(root: Path = YCB_DEFAULT_ROOT, objects: list[str] | None = None, textures: bool = True,
          verify_existing: bool = False, jobs: int = 8, files: list[RemoteFile] | None = None,
          log=print) -> list[Path]:
    """Download what's missing; returns the files downloaded."""
    root = Path(root)
    wanted = select(files if files is not None else list_files(), objects, textures)
    todo = []
    for f in wanted:
        dest = f.dest(root)
        have = verify(f, dest) if verify_existing else (dest.is_file() and dest.stat().st_size == f.size)
        if not have:
            todo.append(f)
    n_obj = len({f.ycb_id for f in wanted})
    if not todo:
        log(f"YCB meshes up to date: {n_obj} objects in {root}")
        return []
    total = sum(f.size for f in todo)
    log(f"Downloading {len(todo)} files ({total / 1e6:.0f} MB) for {n_obj} objects into {root}")
    root.mkdir(parents=True, exist_ok=True)
    (root / "SOURCE.md").write_text(
        f"Downloaded by `uv run in-grasp-fetch-ycb` (in_grasp/ycb.py); not committed (.gitignore).\n\n"
        f"- Source: https://huggingface.co/datasets/{REPO_ID} @ {REVISION}\n"
        f"- License: CC BY 4.0. YCB object and model set (Calli et al., 2015), with fixes by the LL4MA lab.\n"
        f"- Folder renamed: {', '.join(f'{a} -> {b}' for a, b in RENAMES.items())}\n")
    done = [0]
    lock = threading.Lock()
    tty = sys.stderr.isatty()

    def progress(n: int) -> None:
        with lock:
            done[0] += n
            if tty:
                print(f"\r  {done[0] / 1e6:7.0f} / {total / 1e6:.0f} MB", end="", file=sys.stderr, flush=True)

    out, errors = [], []
    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        futures = {pool.submit(download, f, root, REVISION, progress): f for f in todo}
        for fut in as_completed(futures):
            try:
                out.append(fut.result())
            except Exception as e:  # noqa: BLE001 - report every failure, then fail
                errors.append(f"{futures[fut].path}: {e}")
    if tty:
        print(file=sys.stderr)
    if errors:
        raise RuntimeError(f"{len(errors)} of {len(todo)} downloads failed (rerun to retry):\n  "
                           + "\n  ".join(errors[:10]))
    log(f"Done: {len(out)} files, {n_obj} objects in {root}")
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="in-grasp-fetch-ycb", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=YCB_DEFAULT_ROOT,
                    help=f"where to put them (default: {YCB_DEFAULT_ROOT}); point IN_GRASP_YCB_ROOT at "
                         "any other location")
    ap.add_argument("--objects", nargs="*", help="YCB ids (default: all)")
    ap.add_argument("--no-textures", action="store_true", help="skip the textured.obj/.mtl/.png files")
    ap.add_argument("--verify", action="store_true", help="re-hash files already present")
    ap.add_argument("--jobs", type=int, default=8, help="parallel downloads")
    args = ap.parse_args(argv)
    try:
        fetch(args.root, args.objects, not args.no_textures, args.verify, args.jobs)
    except (OSError, RuntimeError, ValueError) as e:
        print(f"in-grasp-fetch-ycb: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
