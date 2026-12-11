"""in-grasp-fetch-ycb (in_grasp/ycb.py), offline: Hugging Face is replaced by in-memory files."""

import hashlib
import io
import shutil
import subprocess
import urllib.request

import pytest

from in_grasp import paths, ycb
from in_grasp.ycb import RemoteFile


def _lfs(path, data):
    return RemoteFile(path, len(data), hashlib.sha256(data).hexdigest(), None)


def _git(path, data):
    sha1 = hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest()
    return RemoteFile(path, len(data), None, sha1)


CONTENT = {
    "013_apple/google_16k/nontextured.stl": b"apple stl",
    "013_apple/google_16k/nontextured.ply": b"apple ply",
    "013_apple/google_16k/textured.obj": b"apple obj",
    "013_apple/google_16k/textured.mtl": b"newmtl apple",
    "013_apple/google_16k/texture_map.png": b"apple png",
    "013_apple/google_16k/textured.dae": b"not needed",
    "013_apple/poisson/nontextured.stl": b"not needed",
    "005_tomato_soup_can-1/google_16k/nontextured.stl": b"can stl",
    "005_tomato_soup_can-1/google_16k/nontextured.ply": b"can ply",
}
FILES = [(_git if p.endswith(".mtl") else _lfs)(p, d) for p, d in CONTENT.items()]


@pytest.fixture
def fake_hf(monkeypatch):
    """urlopen serving CONTENT from resolve URLs; records what was fetched; ``corrupt`` breaks files."""
    state = {"fetched": [], "corrupt": set()}

    class Resp(io.BytesIO):
        headers: dict = {}

        def __enter__(self):
            return self

        def __exit__(self, *a):
            self.close()

    def urlopen(req, timeout=None):
        url = req.full_url if isinstance(req, urllib.request.Request) else req
        path = url.split(f"/resolve/{ycb.REVISION}/", 1)[1]
        state["fetched"].append(path)
        data = CONTENT[path]
        return Resp(b"X" * len(data) if path in state["corrupt"] else data)

    monkeypatch.setattr(urllib.request, "urlopen", urlopen)
    return state


def test_select_takes_the_google_16k_files_in_grasp_reads():
    picked = {f.path for f in ycb.select(FILES)}
    assert picked == {p for p in CONTENT if "/google_16k/" in p and not p.endswith(".dae")}
    meshes = {f.name for f in ycb.select(FILES, textures=False)}
    assert meshes == {"nontextured.stl", "nontextured.ply"}


def test_select_by_object_either_name_and_rejects_unknown():
    assert {f.ycb_id for f in ycb.select(FILES, ["013_apple"])} == {"013_apple"}
    assert {f.ycb_id for f in ycb.select(FILES, ["005_tomato_soup_can"])} == {"005_tomato_soup_can"}
    assert {f.ycb_id for f in ycb.select(FILES, ["005_tomato_soup_can-1"])} == {"005_tomato_soup_can"}
    with pytest.raises(ValueError, match="999_nothing"):
        ycb.select(FILES, ["999_nothing"])


def test_fetch_lays_out_ycb_ids_and_skips_what_is_there(tmp_path, fake_hf):
    got = ycb.fetch(tmp_path, files=FILES, log=lambda *_: None)
    assert len(got) == 7
    assert (tmp_path / "013_apple/google_16k/textured.mtl").read_bytes() == b"newmtl apple"
    assert (tmp_path / "005_tomato_soup_can/google_16k/nontextured.stl").read_bytes() == b"can stl"
    assert not (tmp_path / "005_tomato_soup_can-1").exists()
    assert "@ " + ycb.REVISION in (tmp_path / "SOURCE.md").read_text()
    assert not list(tmp_path.rglob("*.part"))

    fake_hf["fetched"].clear()
    assert ycb.fetch(tmp_path, files=FILES, log=lambda *_: None) == []
    assert fake_hf["fetched"] == []

    # a damaged file of the right size is found by --verify and fetched again
    (tmp_path / "013_apple/google_16k/nontextured.stl").write_bytes(b"x" * len(b"apple stl"))
    assert ycb.fetch(tmp_path, files=FILES, log=lambda *_: None) == []
    assert len(ycb.fetch(tmp_path, files=FILES, verify_existing=True, log=lambda *_: None)) == 1
    assert (tmp_path / "013_apple/google_16k/nontextured.stl").read_bytes() == b"apple stl"


def test_a_corrupt_download_is_not_kept(tmp_path, fake_hf):
    fake_hf["corrupt"] = {"013_apple/google_16k/texture_map.png", "013_apple/google_16k/textured.mtl"}
    with pytest.raises(RuntimeError, match="2 of 7 downloads failed"):
        ycb.fetch(tmp_path, files=FILES, log=lambda *_: None)
    assert not (tmp_path / "013_apple/google_16k/texture_map.png").exists()
    assert not (tmp_path / "013_apple/google_16k/textured.mtl").exists()
    assert not list(tmp_path.rglob("*.part"))
    assert (tmp_path / "013_apple/google_16k/nontextured.stl").is_file()


def test_ycb_root_is_the_repo_folder_unless_overridden(monkeypatch, tmp_path):
    monkeypatch.delenv("IN_GRASP_YCB_ROOT", raising=False)
    assert paths.ycb_root() == paths.REPO_ROOT / "assets" / "ycb"
    monkeypatch.setenv("IN_GRASP_YCB_ROOT", str(tmp_path))
    assert paths.ycb_root() == tmp_path


@pytest.mark.skipif(shutil.which("git") is None or not (paths.REPO_ROOT / ".git").exists(),
                    reason="not a git checkout")
def test_downloaded_meshes_are_git_ignored():
    probe = "assets/ycb/013_apple/google_16k/nontextured.stl"
    r = subprocess.run(["git", "check-ignore", "-q", "--no-index", probe], cwd=paths.REPO_ROOT)
    assert r.returncode == 0, f"{probe} is not ignored by .gitignore"
