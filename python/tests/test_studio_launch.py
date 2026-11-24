"""The launch view — and what it stays on — belong to the browser URL; malformed ones never start a server."""

from types import SimpleNamespace
from urllib.parse import parse_qs, urlparse

import pytest
from botrail import _launcher


def test_launch_opens_and_prints_the_requested_view(monkeypatch, capsys):
    server = SimpleNamespace(url="http://127.0.0.1:12345")
    opened = []
    monkeypatch.setattr(_launcher, "_studio_dir", lambda: "/studio")
    monkeypatch.setattr(_launcher._core, "serve_studio", lambda *args: server)
    monkeypatch.setattr(_launcher.webbrowser, "open", opened.append)
    result = _launcher.studio(None, block=False, view=((5.9, 4.7, 4.0), (1.25, 0, 0.65)))
    assert result is server
    assert parse_qs(urlparse(opened[0]).query) == {"view": ["5.9,4.7,4.0,1.25,0.0,0.65"]}
    assert opened[0] in capsys.readouterr().out
    _launcher.studio(None, block=False)
    assert opened[-1] == server.url


@pytest.mark.parametrize("view", [
    ((1, 2), (0, 0, 0)), ((1, 2, 3),), ((1, 2, 3), (1, 2, 3)),
    ((float("nan"), 2, 3), (0, 0, 0)), ((1, 2, 3), (0, float("inf"), 0)),
])
def test_invalid_launch_view_is_rejected_before_startup(monkeypatch, view):
    def unexpected(*args):
        pytest.fail("invalid view started a server")

    monkeypatch.setattr(_launcher._core, "serve_studio", unexpected)
    with pytest.raises(ValueError, match="view needs"):
        _launcher.studio(None, block=False, view=view)


def test_launch_may_say_what_the_view_stays_on(monkeypatch, capsys):
    """`follow=` rides the URL beside `view=`: the studio keeps its view on
    that thing as it moves."""
    server = SimpleNamespace(url="http://127.0.0.1:12345")
    opened = []
    monkeypatch.setattr(_launcher, "_studio_dir", lambda: "/studio")
    monkeypatch.setattr(_launcher._core, "serve_studio", lambda *args: server)
    monkeypatch.setattr(_launcher.webbrowser, "open", opened.append)
    scene = SimpleNamespace(obstacle_names=["bench", "part/7"], robots=["arm"])
    _launcher.studio(scene, block=False, follow="part/7", view=((2.0, -2.0, 1.5), (0.0, 0.0, 0.5)))
    assert parse_qs(urlparse(opened[-1]).query) == {"view": ["2.0,-2.0,1.5,0.0,0.0,0.5"], "follow": ["part/7"]}
    _launcher.studio(scene, block=False, follow="arm")
    assert parse_qs(urlparse(opened[-1]).query) == {"follow": ["arm"]}
    assert opened[-1] in capsys.readouterr().out


@pytest.mark.parametrize("follow, said", [
    ("", "follow needs the name"), ("  ", "follow needs the name"), (7, "follow needs the name"),
    ("part/8", "no obstacle or robot called 'part/8'"),
])
def test_a_follow_that_names_nothing_is_rejected_before_startup(monkeypatch, follow, said):
    def unexpected(*args):
        pytest.fail("an invalid follow started a server")

    monkeypatch.setattr(_launcher._core, "serve_studio", unexpected)
    scene = SimpleNamespace(obstacle_names=["bench", "part/7"], robots=["arm"])
    with pytest.raises(ValueError, match=said):
        _launcher.studio(scene, block=False, follow=follow)
