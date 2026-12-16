"""Tests for screen_capture — standalone, no openpilot deps.

Guards the onroad bookmark path and (openpilot 1.0, CPU-rendered UI) the offroad
screenshot read from gui_app.screen_frame(). The plugin runs inside the UI process, which
already owns the only bookmarkButton publisher; opening a second one is
accepted silently by msgq and then makes the first publisher's next send()
raise MultiplePublishersError, killing the UI mid-drive (observed 2026-08-11:
black screen + TAKE CONTROL IMMEDIATELY on route 000003ef seg 24).
"""
import importlib.util
import os
import struct
import sys
import zlib
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

_mod_path = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "capture.py"))

# capture.py needs raylib_nb/config at import time. Stub them, then put sys.modules
# back exactly as it was — leaving stubs in place breaks every later test
# module in the session that imports the real ones (speedlimitd does).
_STUBBED = ("raylib_nb", "config",
            "openpilot", "openpilot.system", "openpilot.system.ui",
            "openpilot.system.ui.lib", "openpilot.system.ui.lib.application")
_saved = {name: sys.modules.get(name) for name in _STUBBED}
for name in _STUBBED:
  sys.modules[name] = MagicMock()
sys.modules["config"].MEDIA_DIR = "/tmp"

_spec = importlib.util.spec_from_file_location("_screen_capture_mod", _mod_path,
                                               submodule_search_locations=[])
_cap = importlib.util.module_from_spec(_spec)
try:
  _spec.loader.exec_module(_cap)
finally:
  for name, original in _saved.items():
    if original is None:
      sys.modules.pop(name, None)
    else:
      sys.modules[name] = original


@pytest.fixture
def gui_app(monkeypatch):
  """Stub gui_app whose nav stack the plugin searches."""
  app = SimpleNamespace(_nav_stack=[])
  monkeypatch.setitem(sys.modules, "openpilot.system.ui.lib.application",
                      SimpleNamespace(gui_app=app))
  return app


def test_uses_the_uis_own_bookmark_action(gui_app):
  """The tap must drive the stock handler, never open its own publisher."""
  calls = []
  gui_app._nav_stack = [
    SimpleNamespace(),                                        # unrelated widget
    SimpleNamespace(_on_bookmark_clicked=lambda: calls.append(1)),  # MainLayout
  ]
  assert _cap._send_bookmark() is True
  assert calls == [1]


def test_never_creates_a_publisher():
  """No PubMaster anywhere in the module — that is the whole point."""
  src = open(_mod_path).read()
  assert "PubMaster" not in src
  assert "bookmarkButton'" not in src and 'bookmarkButton"' not in src


def test_reports_failure_when_no_handler_found(gui_app):
  gui_app._nav_stack = [SimpleNamespace(), SimpleNamespace()]
  assert _cap._send_bookmark() is False


def test_survives_a_broken_handler(gui_app):
  """A raising handler must never propagate into the render loop."""
  def boom():
    raise RuntimeError("messaging failure")
  gui_app._nav_stack = [SimpleNamespace(_on_bookmark_clicked=boom)]
  assert _cap._send_bookmark() is False


def test_offroad_tap_still_saves_a_png(monkeypatch):
  """Offroad behaviour is unchanged: capture locally, no bookmark."""
  saved, booked = [], []
  monkeypatch.setattr(_cap, "_is_onroad", lambda: False)
  monkeypatch.setattr(_cap, "_save_png", lambda: saved.append(1))
  monkeypatch.setattr(_cap, "_send_bookmark", lambda: booked.append(1))
  _cap._capture_pending = True
  _cap.on_post_end_drawing(None)
  assert saved == [1] and booked == []


def test_onroad_tap_bookmarks_without_touching_the_gpu(monkeypatch):
  saved, booked = [], []
  monkeypatch.setattr(_cap, "_is_onroad", lambda: True)
  monkeypatch.setattr(_cap, "_save_png", lambda: saved.append(1))
  monkeypatch.setattr(_cap, "_send_bookmark", lambda: booked.append(1))
  _cap._capture_pending = True
  _cap.on_post_end_drawing(None)
  assert booked == [1] and saved == []



# --- offroad screenshot from the CPU-rendered frame (openpilot 1.0) -----------------

def _decode_png(path):
  """Minimal PNG reader for the 8-bit RGB, filter-0 files the plugin writes."""
  data = open(path, 'rb').read()
  assert data[:8] == b'\x89PNG\r\n\x1a\n'
  pos, idat, ihdr = 8, b'', None
  while pos < len(data):
    n, typ = struct.unpack('>I4s', data[pos:pos + 8])
    body = data[pos + 8:pos + 8 + n]
    assert struct.unpack('>I', data[pos + 8 + n:pos + 12 + n])[0] == zlib.crc32(typ + body) & 0xffffffff
    if typ == b'IHDR':
      ihdr = struct.unpack('>IIBBBBB', body)
    elif typ == b'IDAT':
      idat += body
    pos += 12 + n
  w, h, depth, ctype = ihdr[0], ihdr[1], ihdr[2], ihdr[3]
  assert (depth, ctype) == (8, 2)
  raw = zlib.decompress(idat)
  rows = np.frombuffer(raw, np.uint8).reshape(h, 1 + 3 * w)
  assert (rows[:, 0] == 0).all()
  return rows[:, 1:].reshape(h, w, 3)


def _frame(h=6, w=8):
  """A bottom-up RGBA framebuffer with a distinct value per row so a missing flip shows."""
  f = np.zeros((h, w, 4), np.uint8)
  for y in range(h):
    f[y, :, 0] = y * 10 + 1     # R encodes the bottom-up row index
    f[y, :, 1] = np.arange(w) * 5
    f[y, :, 2] = 200
    f[y, :, 3] = 255
  return f


def test_snapshot_flips_rows_drops_alpha_and_copies(gui_app):
  fb = _frame()
  gui_app.screen_frame = lambda: fb
  snap = _cap._snapshot()
  assert snap.shape == (6, 8, 3) and snap.dtype == np.uint8
  assert snap[0, 0, 0] == 5 * 10 + 1 and snap[5, 0, 0] == 1      # top row of the image = last framebuffer row
  fb[:] = 0                                                      # the next frame overwrites the view
  assert snap[0, 0, 0] == 51 and snap[0, 3, 1] == 15 and snap[0, 0, 2] == 200


def test_encode_png_round_trips(tmp_path):
  rgb = np.random.RandomState(1).randint(0, 256, (7, 9, 3)).astype(np.uint8)
  path = tmp_path / 'x.png'
  _cap._write_png(rgb, str(path))
  assert (_decode_png(path) == rgb).all()
  assert not [p for p in tmp_path.iterdir() if p.name != 'x.png']   # no leftover temp file


def test_offroad_save_writes_the_flipped_frame_without_alpha(gui_app, tmp_path, monkeypatch):
  fb = _frame()
  gui_app.screen_frame = lambda: fb
  monkeypatch.setattr(_cap, "SCREENSHOT_DIR", str(tmp_path / 'shots'))
  _cap._snapshot_for_tap()
  name = _cap._save_png()
  assert name and name.startswith('capture_') and name.endswith('.png')
  _cap._join_writer()
  img = _decode_png(tmp_path / 'shots' / name)
  assert img.shape == (6, 8, 3) and img[0, 0, 0] == 51 and img[5, 0, 0] == 1


def test_save_without_a_snapshot_is_a_no_op(tmp_path, monkeypatch):
  monkeypatch.setattr(_cap, "SCREENSHOT_DIR", str(tmp_path / 'shots'))
  _cap._pending_snapshot = None
  assert _cap._save_png() is None
  assert not (tmp_path / 'shots').exists()


def test_frame_read_failure_never_raises_into_the_render_loop(gui_app):
  def boom():
    raise RuntimeError('no framebuffer')
  gui_app.screen_frame = boom
  assert _cap._snapshot_for_tap() is None


def test_tap_snapshot_is_taken_before_the_icon_and_flash_are_drawn(gui_app, monkeypatch):
  """The icon and flash are drawn into the same CPU framebuffer now (no separate render
  texture), so the capture has to happen before them or they would be in every screenshot."""
  order = []
  gui_app.width, gui_app.height = 8, 6
  gui_app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=4, y=5))]
  gui_app.screen_frame = lambda: order.append('read') or _frame()
  rl = SimpleNamespace(
    Rectangle=lambda *a: a, Color=lambda *a: a, Vector2=lambda *a: a,
    check_collision_point_rec=lambda p, r: True,
    draw_rectangle_rounded=lambda *a: order.append('draw'), draw_rectangle=lambda *a: order.append('draw'),
    draw_circle=lambda *a: order.append('draw'), draw_ring=lambda *a: order.append('draw'))
  monkeypatch.setattr(_cap, 'rl', rl)
  monkeypatch.setattr(_cap, '_is_onroad', lambda: False)
  monkeypatch.setattr(_cap, '_initialized', False)
  monkeypatch.setattr(_cap, '_last_capture', 0.0)
  _cap.on_pre_end_drawing(None)
  assert order[0] == 'read' and 'draw' in order
  assert _cap._capture_pending is True


def test_onroad_tap_never_reads_the_framebuffer(gui_app, monkeypatch):
  reads = []
  gui_app.width, gui_app.height = 8, 6
  gui_app.mouse_events = [SimpleNamespace(left_released=True, pos=SimpleNamespace(x=4, y=5))]
  gui_app.screen_frame = lambda: reads.append(1) or _frame()
  rl = SimpleNamespace(
    Rectangle=lambda *a: a, Color=lambda *a: a, Vector2=lambda *a: a,
    check_collision_point_rec=lambda p, r: True,
    draw_rectangle_rounded=lambda *a: None, draw_rectangle=lambda *a: None,
    draw_circle=lambda *a: None, draw_ring=lambda *a: None)
  monkeypatch.setattr(_cap, 'rl', rl)
  monkeypatch.setattr(_cap, '_is_onroad', lambda: True)
  monkeypatch.setattr(_cap, '_initialized', False)
  monkeypatch.setattr(_cap, '_last_capture', 0.0)
  _cap.on_pre_end_drawing(None)
  assert reads == [] and _cap._capture_pending is True


def test_no_removed_render_texture_or_pyray_api_left():
  src = open(_mod_path).read()
  for gone in ('_render_texture', 'pyray', 'load_image_from_texture', 'export_image', 'image_flip_vertical'):
    assert gone not in src
  assert 'screen_frame()' in src
