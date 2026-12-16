# coding: utf-8
"""Headless tests for iolib.to_colour (plain CPython, no Rhino).

Run from the repo root:  python tests/test_iolib_colour.py   (or: python -m pytest -q tests)
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'libs'))
import iolib as io  # noqa: E402


class FakeColor:
    """Stand-in for System.Drawing.Color / a GH colour."""
    def __init__(self, a, r, g, b):
        self.A, self.R, self.G, self.B = a, r, g, b


def raises(value):
    try:
        io.to_colour("c", value)
    except io.ValidationError:
        return True
    return False


def test_gh_colour():
    assert io.to_colour("c", FakeColor(128, 10, 20, 30)) == (128, 10, 20, 30)


def test_numbers():
    assert io.to_colour("c", (10, 20, 30)) == (255, 10, 20, 30)
    assert io.to_colour("c", [0, 10, 20, 30]) == (0, 10, 20, 30)
    assert io.to_colour("c", (1.0, 0.5, 0.0)) == (255, 255, 128, 0)
    assert io.to_colour("c", (1, 0, 0)) == (255, 1, 0, 0)  # ints are 0..255


def test_text():
    assert io.to_colour("c", "10, 20, 30") == (255, 10, 20, 30)
    assert io.to_colour("c", "0.0,1.0,0.0") == (255, 0, 255, 0)
    assert io.to_colour("c", "#FF8000") == (255, 255, 128, 0)
    assert io.to_colour("c", "#80FF8000") == (128, 255, 128, 0)


def test_packed():
    assert io.to_colour("c", 0xFF8000) == (255, 255, 128, 0)
    assert io.to_colour("c", -16776961) == (255, 0, 0, 255)  # Color.Blue.ToArgb()


def test_invalid():
    for bad in (None, True, "#12345", "#GGGGGG", "1,2", "a,b,c", (300, 0, 0),
                (-1, 0, 0), (1, 2), object(), "notacolour"):
        assert raises(bad), bad


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok", name)
