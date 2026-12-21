#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Tiles the panel and RViz2 inside the Xephyr window and keeps them there.

This is a small program, not a ROS node, and it is the only part of the bench
that talks to X11. It uses libX11 through ctypes.

WHY IT EXISTS
  The panel and RViz2 run inside one Xephyr display. Without a layout manager
  each window opens at its own size and the operator has to arrange them by
  hand, and again every time the Xephyr window is resized.

WHAT IT DOES
  1. Tiles: nema_gui on the left at the ratio NEMA_GUI_RATIO of the width,
     rviz2 on the right, both at full height.
  2. Re-tiles when the Xephyr window is resized.
  3. Snaps a window back to its place whenever it is moved or resized.

HOW IT FINDS THE WINDOWS
  It scans the window tree of the display, down to depth 3, because Qt may put
  an internal window between the root and the application window. A title is
  read from _NET_WM_NAME (UTF-8, modern Qt) with WM_NAME as the fallback. The
  panel is the window whose title contains 'Control Panel', which is the
  win_title text of the English table in i18n.py (the Spanish title, 'Panel de
  Control', does not match), and RViz2 the one whose title contains 'RViz' or
  'rviz'. It tries every 0.5 s for up to 30 s (60 attempts).

ENVIRONMENT
  DISPLAY (default ':10'): the Xephyr display to manage.
  NEMA_GUI_RATIO (default 0.2): the panel's share of the width.

WHAT IT DOES NOT DO
  It does not start the panel, RViz2 or Xephyr, and it does not use ROS.
"""

import ctypes
import ctypes.util
import os
import time

# Share of the Xephyr width given to the panel [fraction].
GUI_RATIO = float(os.environ.get('NEMA_GUI_RATIO', '0.2'))
# Smallest sizes the layout allows [px], so a very small Xephyr window does not
# squeeze a window to nothing.
MIN_GUI_W = 200
MIN_RVIZ_W = 200
MIN_H = 100

# ---- Xlib bindings ----
_x11 = ctypes.CDLL(ctypes.util.find_library('X11'))

Display_p = ctypes.c_void_p
Window = ctypes.c_ulong
Bool = ctypes.c_int
Status = ctypes.c_int
Atom = ctypes.c_ulong


# X11 structures; XEvent is a raw buffer big enough for any event.
class XEvent(ctypes.Structure):
    _fields_ = [('pad', ctypes.c_long * 24)]


class XConfigureEvent(ctypes.Structure):
    _fields_ = [
        ('type', ctypes.c_int), ('serial', ctypes.c_ulong),
        ('send_event', Bool), ('display', Display_p),
        ('event', Window), ('window', Window),
        ('x', ctypes.c_int), ('y', ctypes.c_int),
        ('width', ctypes.c_int), ('height', ctypes.c_int),
        ('border_width', ctypes.c_int), ('above', Window),
        ('override_redirect', Bool),
    ]


class XWindowAttributes(ctypes.Structure):
    _fields_ = [
        ('x', ctypes.c_int), ('y', ctypes.c_int),
        ('width', ctypes.c_int), ('height', ctypes.c_int),
        ('border_width', ctypes.c_int), ('depth', ctypes.c_int),
        ('visual', ctypes.c_void_p), ('root', Window),
        ('class_', ctypes.c_int), ('bit_gravity', ctypes.c_int),
        ('win_gravity', ctypes.c_int), ('backing_store', ctypes.c_int),
        ('backing_planes', ctypes.c_ulong), ('backing_pixel', ctypes.c_ulong),
        ('save_under', Bool), ('colormap', ctypes.c_ulong),
        ('map_installed', Bool), ('map_state', ctypes.c_int),
        ('all_event_masks', ctypes.c_long), ('your_event_mask', ctypes.c_long),
        ('do_not_propagate_mask', ctypes.c_long),
        ('override_redirect', Bool), ('screen', ctypes.c_void_p),
    ]


_x11.XOpenDisplay.restype = Display_p
_x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
_x11.XDefaultRootWindow.restype = Window
_x11.XDefaultRootWindow.argtypes = [Display_p]
_x11.XSelectInput.argtypes = [Display_p, Window, ctypes.c_long]
_x11.XNextEvent.argtypes = [Display_p, ctypes.POINTER(XEvent)]
_x11.XFlush.argtypes = [Display_p]
_x11.XGetWindowAttributes.restype = Status
_x11.XGetWindowAttributes.argtypes = [
    Display_p, Window, ctypes.POINTER(XWindowAttributes),
]
_x11.XMoveResizeWindow.argtypes = [
    Display_p, Window, ctypes.c_int, ctypes.c_int, ctypes.c_uint, ctypes.c_uint,
]
_x11.XRaiseWindow.argtypes = [Display_p, Window]
_x11.XQueryTree.restype = Status
_x11.XQueryTree.argtypes = [
    Display_p, Window,
    ctypes.POINTER(Window), ctypes.POINTER(Window),
    ctypes.POINTER(ctypes.POINTER(Window)),
    ctypes.POINTER(ctypes.c_uint),
]
_x11.XFetchName.restype = Status
_x11.XFetchName.argtypes = [Display_p, Window, ctypes.POINTER(ctypes.c_char_p)]
_x11.XFree.argtypes = [ctypes.c_void_p]
_x11.XInternAtom.restype = Atom
_x11.XInternAtom.argtypes = [Display_p, ctypes.c_char_p, Bool]
_x11.XGetWindowProperty.restype = ctypes.c_int
_x11.XGetWindowProperty.argtypes = [
    Display_p, Window, Atom, ctypes.c_long, ctypes.c_long,
    Bool, Atom,
    ctypes.POINTER(Atom), ctypes.POINTER(ctypes.c_int),
    ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
    ctypes.POINTER(ctypes.POINTER(ctypes.c_ubyte)),
]

# Xlib event masks and the event type this program reacts to.
SubstructureNotifyMask = 1 << 19
StructureNotifyMask = 1 << 17
ConfigureNotify = 22


def _get_title(dpy, wid, atom_net_wm_name, atom_utf8):
    """Read a window title: _NET_WM_NAME (UTF-8) with a WM_NAME fallback."""
    actual_type = Atom()
    actual_format = ctypes.c_int()
    n_items = ctypes.c_ulong()
    bytes_after = ctypes.c_ulong()
    prop = ctypes.POINTER(ctypes.c_ubyte)()

    ret = _x11.XGetWindowProperty(
        dpy, wid, atom_net_wm_name, 0, 1024, False, atom_utf8,
        ctypes.byref(actual_type), ctypes.byref(actual_format),
        ctypes.byref(n_items), ctypes.byref(bytes_after),
        ctypes.byref(prop)
    )
    if ret == 0 and actual_type.value != 0 and n_items.value > 0:
        title = bytes(prop[:n_items.value]).decode('utf-8', errors='ignore')
        _x11.XFree(prop)
        return title
    if prop:
        _x11.XFree(prop)

    name = ctypes.c_char_p()
    if _x11.XFetchName(dpy, wid, ctypes.byref(name)) and name.value:
        title = name.value.decode(errors='ignore')
        _x11.XFree(name)
        return title

    return ''


def _search_tree(dpy, window, atom_net_wm_name, atom_utf8, found, depth=0):
    """Recursively search windows by title (up to depth 3)."""
    if depth > 3:
        return

    root_ret = Window()
    parent = Window()
    children = ctypes.POINTER(Window)()
    n_children = ctypes.c_uint()

    if not _x11.XQueryTree(dpy, window,
                           ctypes.byref(root_ret), ctypes.byref(parent),
                           ctypes.byref(children), ctypes.byref(n_children)):
        return

    for i in range(n_children.value):
        wid = children[i]
        title = _get_title(dpy, wid, atom_net_wm_name, atom_utf8)
        if title:
            if 'Control Panel' in title and 'gui' not in found:
                found['gui'] = wid
                print(f'  -> GUI found: "{title}" (wid={wid})')
            elif ('RViz' in title or 'rviz' in title) and 'rviz' not in found:
                found['rviz'] = wid
                print(f'  -> RViz found: "{title}" (wid={wid})')
        # Keep searching children even without a title (Qt internal windows)
        if len(found) < 2:
            _search_tree(dpy, wid, atom_net_wm_name, atom_utf8, found, depth + 1)

    _x11.XFree(children)


# ---- Finding the windows ----

def find_windows(dpy, root, atom_net_wm_name, atom_utf8):
    """Return {'gui': window id, 'rviz': window id} for the windows found so far."""
    found = {}
    _search_tree(dpy, root, atom_net_wm_name, atom_utf8, found)
    return found


# ---- Layout ----

def compute_layout(ratio, total_w, total_h):
    """Return the tile of each window as (x, y, w, h) of the panel then of RViz2 [px]."""
    h = max(MIN_H, total_h)
    gui_w = max(MIN_GUI_W, int(ratio * total_w))
    rviz_w = max(MIN_RVIZ_W, total_w - gui_w)
    return (0, 0, gui_w, h, gui_w, 0, rviz_w, h)


def apply_layout(dpy, windows, ratio, total_w, total_h):
    """Move and resize the windows found to their tiles and raise RViz2."""
    gx, gy, gw, gh, rx, ry, rw, rh = compute_layout(ratio, total_w, total_h)
    if 'gui' in windows:
        _x11.XMoveResizeWindow(dpy, windows['gui'], gx, gy, gw, gh)
    if 'rviz' in windows:
        _x11.XMoveResizeWindow(dpy, windows['rviz'], rx, ry, rw, rh)
        _x11.XRaiseWindow(dpy, windows['rviz'])
    _x11.XFlush(dpy)


# ---- Main loop ----

def main():
    """Find the windows, tile them and then react to configure events until killed."""
    display_name = os.environ.get('DISPLAY', ':10').encode()
    dpy = _x11.XOpenDisplay(display_name)
    if not dpy:
        print(f'ERROR: could not open display {display_name.decode()}')
        return

    root = _x11.XDefaultRootWindow(dpy)

    atom_net_wm_name = _x11.XInternAtom(dpy, b'_NET_WM_NAME', False)
    atom_utf8 = _x11.XInternAtom(dpy, b'UTF8_STRING', False)

    _x11.XSelectInput(dpy, root, SubstructureNotifyMask | StructureNotifyMask)
    _x11.XFlush(dpy)

    attrs = XWindowAttributes()
    _x11.XGetWindowAttributes(dpy, root, ctypes.byref(attrs))
    total_w, total_h = attrs.width, attrs.height
    ratio = GUI_RATIO

    print(f'xephyr_resize: searching windows on {display_name.decode()} ({total_w}x{total_h})...')
    windows = {}
    for attempt in range(60):
        windows = find_windows(dpy, root, atom_net_wm_name, atom_utf8)
        if 'gui' in windows and 'rviz' in windows:
            break
        time.sleep(0.5)

    if len(windows) < 2:
        print(f'xephyr_resize: WARN — only found: {list(windows.keys())}')
    else:
        print(f'xephyr_resize: ready — applying layout {total_w}x{total_h}, ratio={ratio:.1%}')
        apply_layout(dpy, windows, ratio, total_w, total_h)

    gx, gy, gw, gh, rx, ry, rw, rh = compute_layout(ratio, total_w, total_h)

    event = XEvent()
    while True:
        _x11.XNextEvent(dpy, ctypes.byref(event))
        if event.pad[0] != ConfigureNotify:
            continue

        cfg = ctypes.cast(ctypes.byref(event),
                          ctypes.POINTER(XConfigureEvent)).contents

        if cfg.window == root and (cfg.width != total_w or cfg.height != total_h):
            total_w, total_h = cfg.width, cfg.height
            windows = find_windows(dpy, root, atom_net_wm_name, atom_utf8)
            apply_layout(dpy, windows, ratio, total_w, total_h)
            gx, gy, gw, gh, rx, ry, rw, rh = compute_layout(ratio, total_w, total_h)
            print(f'xephyr_resize: resize -> {total_w}x{total_h}')

        elif 'gui' in windows and cfg.window == windows['gui']:
            if cfg.x != gx or cfg.y != gy or cfg.width != gw or cfg.height != gh:
                _x11.XMoveResizeWindow(dpy, windows['gui'], gx, gy, gw, gh)
                _x11.XFlush(dpy)

        elif 'rviz' in windows and cfg.window == windows['rviz']:
            if cfg.x != rx or cfg.y != ry or cfg.width != rw or cfg.height != rh:
                _x11.XMoveResizeWindow(dpy, windows['rviz'], rx, ry, rw, rh)
                _x11.XRaiseWindow(dpy, windows['rviz'])
                _x11.XFlush(dpy)


if __name__ == '__main__':
    main()
