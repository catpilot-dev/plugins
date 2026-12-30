"""Screen capture plugin — dim camera icon tap zone at bottom center.

Offroad: saves PNG screenshot to /data/media/screenshots/ (GUI documentation).
         openpilot 1.0 renders the UI on the CPU, so the frame is already in
         memory: gui_app.screen_frame() is an (h, w, 4) RGBA view of the
         framebuffer, rows bottom-up, overwritten by the next frame. It is
         copied (flipped, alpha dropped) on the tap frame, before this plugin
         draws its own icon and flash into the same buffer, and the PNG is
         encoded and written on a background thread.
Onroad:  triggers the UI's own Bookmark action (→ userBookmark in rlog). No
         frame read, no disk write, and no publisher of its own — a tap
         costs two msgq publishes, so it can never stall the driving UI. COD's
         background screenshot worker later renders the exact HUD frame
         offline with full fidelity and drops it into
         /data/media/screenshots/ where bookmark rows pick it up.
"""
import os
import struct
import threading
import time
import zlib
from config import MEDIA_DIR
import numpy as np
import raylib_nb as rl

SCREENSHOT_DIR = os.path.join(MEDIA_DIR, 'screenshots')
TAP_W = 200
TAP_H = 80
FLASH_FRAMES = 2
COOLDOWN = 1.0  # seconds between captures

# Camera icon dimensions (centered within tap zone)
ICON_W = 84
ICON_H = 60
ICON_ALPHA = 50  # subtle but visible

_initialized = False
_tap_rect = None  # rl.Rectangle
_icon_x = 0
_icon_y = 0
_flash_remaining = 0
_last_capture = 0.0
_capture_pending = False   # set by pre_end_drawing, consumed by post_end_drawing
_pending_snapshot = None   # offroad tap: (h, w, 3) uint8 copy of the frame, top row first
_writer = None             # background PNG writer thread


def _ensure_init():
    global _initialized, _tap_rect, _icon_x, _icon_y
    if _initialized:
        return
    _initialized = True
    from openpilot.system.ui.lib.application import gui_app
    w, h = gui_app.width, gui_app.height
    _tap_rect = rl.Rectangle(
        (w - TAP_W) / 2,
        h - TAP_H,
        TAP_W,
        TAP_H,
    )
    _icon_x = int(w / 2)
    _icon_y = int(h - TAP_H / 2)


def _draw_camera_icon(cx, cy, alpha):
    """Draw a simple camera icon centered at (cx, cy)."""
    color = rl.Color(255, 255, 255, alpha)
    hw, hh = ICON_W // 2, ICON_H // 2

    # Camera body — rounded rectangle
    body_top = cy - hh + 5
    rl.draw_rectangle_rounded(
        rl.Rectangle(cx - hw, body_top, ICON_W, ICON_H - 5),
        0.3, 4, color,
    )
    # Viewfinder bump on top
    rl.draw_rectangle(cx - 8, cy - hh, 16, 7, color)
    # Lens circle (dark cutout)
    lens_r = int(ICON_H * 0.28)
    rl.draw_circle(cx, cy + 3, lens_r + 2, rl.Color(0, 0, 0, alpha))
    # Lens ring
    rl.draw_ring(rl.Vector2(cx, cy + 3), lens_r, lens_r + 3, 0, 360, 36, color)


def _is_onroad():
    """Check if device is onroad via ui_state."""
    try:
        from openpilot.selfdrive.ui.ui_state import UIState
        return UIState().started
    except Exception:
        return False


def _snapshot():
    """Copy of the CPU-rendered frame: rows flipped to top-first, alpha dropped.

    screen_frame() is a view of the live framebuffer (bottom-up RGBA) that the next
    frame overwrites, so the copy is what makes it safe to encode off-thread.
    """
    from openpilot.system.ui.lib.application import gui_app
    return gui_app.screen_frame()[::-1, :, :3].copy()


def _snapshot_for_tap():
    """Take the snapshot for a tap; never raises into the render loop."""
    global _pending_snapshot
    try:
        _pending_snapshot = _snapshot()
    except Exception:
        _pending_snapshot = None
    return _pending_snapshot


def _png_chunk(kind, data):
    return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff)


def _write_png(rgb, path):
    """Encode an (h, w, 3) uint8 array as an 8-bit RGB PNG (filter 0) and move it into place."""
    h, w, _ = rgb.shape
    raw = np.zeros((h, 1 + 3 * w), np.uint8)   # each scanline starts with its filter byte (0 = none)
    raw[:, 1:] = rgb.reshape(h, 3 * w)
    png = (b'\x89PNG\r\n\x1a\n'
           + _png_chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
           + _png_chunk(b'IDAT', zlib.compress(raw.tobytes(), 6))
           + _png_chunk(b'IEND', b''))
    tmp = path + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(png)
    os.replace(tmp, path)


def _write_png_bg(rgb, path):
    """Background thread: encode and write the PNG. Never raises."""
    try:
        _write_png(rgb, path)
    except Exception:
        pass


def _join_writer(timeout=10.0):
    t = _writer
    if t is not None:
        t.join(timeout)


def _save_png():
    """Write the snapshot taken on the tap frame. Returns the filename or None.

    Called from on_post_end_drawing. The frame was already copied in
    on_pre_end_drawing; encoding and the disk write run on a daemon thread.
    """
    global _pending_snapshot, _writer
    rgb, _pending_snapshot = _pending_snapshot, None
    if rgb is None:
        return None
    os.makedirs(SCREENSHOT_DIR, exist_ok=True)
    ts = time.strftime('%Y%m%d_%H%M%S')
    filename = f'capture_{ts}.png'
    path = os.path.join(SCREENSHOT_DIR, filename)
    _writer = threading.Thread(target=_write_png_bg, args=(rgb, path), daemon=True)
    _writer.start()
    return filename


def _send_bookmark():
    """Bookmark the moment using the UI's own publisher.

    Never open a bookmarkButton socket here. The UI process already owns the
    only publisher for that topic (MainLayout creates it at startup), and
    msgq silently accepts a second publisher in the same process, then makes
    the *first* one's next send() raise MultiplePublishersError. That killed
    the UI — black screen plus a TAKE CONTROL IMMEDIATELY alert on a moving
    car — the next time the driver pressed the stock Bookmark button.

    Driving the stock action instead means one publisher, one code path.
    """
    try:
        from openpilot.system.ui.lib.application import gui_app
        for widget in getattr(gui_app, '_nav_stack', ()):
            handler = getattr(widget, '_on_bookmark_clicked', None)
            if callable(handler):
                handler()
                return True
    except Exception:
        pass
    return False


def on_pre_end_drawing(default):
    """Detect a tap, snapshot the frame (offroad), then draw the icon + flash.

    The CPU renderer has a single framebuffer, so anything drawn here would show in
    the capture: the snapshot is taken first, and this hook is registered at priority
    0 so it also runs before other plugins' overlays.
    """
    global _flash_remaining, _last_capture, _capture_pending
    _ensure_init()

    from openpilot.system.ui.lib.application import gui_app

    # Detect tap — set flag for post_end_drawing to act on
    now = time.monotonic()
    if now - _last_capture > COOLDOWN:
        for ev in gui_app.mouse_events:
            if ev.left_released and rl.check_collision_point_rec(
                    rl.Vector2(ev.pos.x, ev.pos.y), _tap_rect):
                if not _is_onroad():
                    _snapshot_for_tap()   # before anything of ours is drawn
                _capture_pending = True
                _flash_remaining = FLASH_FRAMES
                _last_capture = now
                break

    # Dim camera icon
    _draw_camera_icon(_icon_x, _icon_y, ICON_ALPHA)

    # Visual feedback — brief white flash
    if _flash_remaining > 0:
        rl.draw_rectangle(0, 0, gui_app.width, gui_app.height,
                                            rl.Color(255, 255, 255, 60))
        _flash_remaining -= 1


def on_post_end_drawing(default):
    """Act on a tap after end_drawing().

    Onroad the tap bookmarks and nothing else: no frame read, no disk write.
    COD's screenshot worker renders the HUD frame offline. Offroad the frame was
    already copied in on_pre_end_drawing; this hands it to the writer thread.
    """
    global _capture_pending
    if not _capture_pending:
        return
    _capture_pending = False

    if _is_onroad():
        _send_bookmark()
    else:
        _save_png()


def on_render_overlay(default, content_rect):
    """Register tap zone so onroad sidebar toggle is suppressed."""
    _ensure_init()
    from openpilot.selfdrive.ui.onroad.overlay_zones import register_rect_zone
    register_rect_zone(_tap_rect.x, _tap_rect.y, _tap_rect.width, _tap_rect.height)


def on_health_check(acc, **kwargs):
    return {**acc, "screen_capture": {"status": "ok"}}
