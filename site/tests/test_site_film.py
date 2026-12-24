"""The film section of the page: the video and its poster are copied by build.py and exist."""

from pathlib import Path

import build

SITE = Path(build.__file__).resolve().parent


def test_media_files_are_committed():
    for name in build.FILM:
        f = build.MEDIA / name
        assert f.exists(), f"{f} is missing"
    assert (build.MEDIA / "hexaswarm.mp4").stat().st_size < 25e6, "keep the committed film under 25 MB"
    assert (build.MEDIA / "hero-loop.mp4").stat().st_size < 1.5e6, "the hero loop loads with the page: keep it small"


def test_page_points_at_the_copied_film():
    html = (SITE / "index.html").read_text(encoding="utf-8")
    for name in build.FILM:
        assert f"assets/{name}" in html


def test_copy_film_puts_both_files_into_assets(tmp_path, monkeypatch):
    monkeypatch.setattr(build, "ASSETS", tmp_path)
    assert build.copy_film() == [f"assets/{n}" for n in build.FILM]
    for name in build.FILM:
        assert (tmp_path / name).stat().st_size == (build.MEDIA / name).stat().st_size
