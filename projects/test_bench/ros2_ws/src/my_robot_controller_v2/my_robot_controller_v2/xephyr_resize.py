#!/usr/bin/env python3
"""
xephyr_resize.py — Gestor de layout para el display Xephyr (V2).

[V2] Versión de refactor (pkg my_robot_controller_v2). Funcionalidad idéntica
al original; copiado para mantener todas las piezas del sistema en el árbol
nema_digital_twin_v2/.

  1. RESIZE: cuando el usuario redimensiona la ventana Xephyr, reposiciona
     nema_gui y rviz2 manteniendo la proporción izquierda/derecha.

  2. SNAP-BACK: devuelve las ventanas a su posición si alguien las mueve.

Usa libX11 via ctypes. Busca ventanas por _NET_WM_NAME (UTF-8, Qt5/6 moderno)
con fallback a WM_NAME (legacy), buscando tanto hijos directos de root como
nietos (Qt puede interponer una ventana interna entre root y la app).
"""

import ctypes
import ctypes.util
import time
import os

GUI_RATIO = float(os.environ.get('NEMA_GUI_RATIO', '0.2'))
MIN_GUI_W  = 200
MIN_RVIZ_W = 200
MIN_H      = 100

_x11 = ctypes.CDLL(ctypes.util.find_library('X11'))

Display_p = ctypes.c_void_p
Window    = ctypes.c_ulong
Bool      = ctypes.c_int
Status    = ctypes.c_int
Atom      = ctypes.c_ulong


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


_x11.XOpenDisplay.restype          = Display_p
_x11.XOpenDisplay.argtypes         = [ctypes.c_char_p]
_x11.XDefaultRootWindow.restype    = Window
_x11.XDefaultRootWindow.argtypes   = [Display_p]
_x11.XSelectInput.argtypes         = [Display_p, Window, ctypes.c_long]
_x11.XNextEvent.argtypes           = [Display_p, ctypes.POINTER(XEvent)]
_x11.XFlush.argtypes               = [Display_p]
_x11.XGetWindowAttributes.restype  = Status
_x11.XGetWindowAttributes.argtypes = [Display_p, Window,
                                       ctypes.POINTER(XWindowAttributes)]
_x11.XMoveResizeWindow.argtypes    = [Display_p, Window,
                                       ctypes.c_int, ctypes.c_int,
                                       ctypes.c_uint, ctypes.c_uint]
_x11.XRaiseWindow.argtypes         = [Display_p, Window]
_x11.XQueryTree.restype            = Status
_x11.XQueryTree.argtypes           = [Display_p, Window,
                                       ctypes.POINTER(Window), ctypes.POINTER(Window),
                                       ctypes.POINTER(ctypes.POINTER(Window)),
                                       ctypes.POINTER(ctypes.c_uint)]
_x11.XFetchName.restype            = Status
_x11.XFetchName.argtypes           = [Display_p, Window, ctypes.POINTER(ctypes.c_char_p)]
_x11.XFree.argtypes                = [ctypes.c_void_p]
_x11.XInternAtom.restype           = Atom
_x11.XInternAtom.argtypes          = [Display_p, ctypes.c_char_p, Bool]
_x11.XGetWindowProperty.restype    = ctypes.c_int
_x11.XGetWindowProperty.argtypes   = [
    Display_p, Window, Atom, ctypes.c_long, ctypes.c_long,
    Bool, Atom,
    ctypes.POINTER(Atom), ctypes.POINTER(ctypes.c_int),
    ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
    ctypes.POINTER(ctypes.POINTER(ctypes.c_ubyte)),
]

SubstructureNotifyMask = 1 << 19
StructureNotifyMask    = 1 << 17
ConfigureNotify        = 22


def _get_title(dpy, wid, atom_net_wm_name, atom_utf8):
    """Lee el título de una ventana: _NET_WM_NAME (UTF-8) con fallback a WM_NAME."""
    actual_type   = Atom()
    actual_format = ctypes.c_int()
    n_items       = ctypes.c_ulong()
    bytes_after   = ctypes.c_ulong()
    prop          = ctypes.POINTER(ctypes.c_ubyte)()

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
    """Busca recursivamente ventanas por título (hasta profundidad 3)."""
    if depth > 3:
        return

    root_ret   = Window()
    parent     = Window()
    children   = ctypes.POINTER(Window)()
    n_children = ctypes.c_uint()

    if not _x11.XQueryTree(dpy, window,
                            ctypes.byref(root_ret), ctypes.byref(parent),
                            ctypes.byref(children), ctypes.byref(n_children)):
        return

    for i in range(n_children.value):
        wid   = children[i]
        title = _get_title(dpy, wid, atom_net_wm_name, atom_utf8)
        if title:
            if 'Panel de Control' in title and 'gui' not in found:
                found['gui'] = wid
                print(f'  → GUI encontrado: "{title}" (wid={wid})')
            elif ('RViz' in title or 'rviz' in title) and 'rviz' not in found:
                found['rviz'] = wid
                print(f'  → RViz encontrado: "{title}" (wid={wid})')
        # Seguir buscando en hijos aunque no haya título (ventanas internas Qt)
        if len(found) < 2:
            _search_tree(dpy, wid, atom_net_wm_name, atom_utf8, found, depth + 1)

    _x11.XFree(children)


def find_windows(dpy, root, atom_net_wm_name, atom_utf8):
    found = {}
    _search_tree(dpy, root, atom_net_wm_name, atom_utf8, found)
    return found


def compute_layout(ratio, total_w, total_h):
    h      = max(MIN_H, total_h)
    gui_w  = max(MIN_GUI_W, int(ratio * total_w))
    rviz_w = max(MIN_RVIZ_W, total_w - gui_w)
    return (0, 0, gui_w, h, gui_w, 0, rviz_w, h)


def apply_layout(dpy, windows, ratio, total_w, total_h):
    gx, gy, gw, gh, rx, ry, rw, rh = compute_layout(ratio, total_w, total_h)
    if 'gui' in windows:
        _x11.XMoveResizeWindow(dpy, windows['gui'],  gx, gy, gw, gh)
    if 'rviz' in windows:
        _x11.XMoveResizeWindow(dpy, windows['rviz'], rx, ry, rw, rh)
        _x11.XRaiseWindow(dpy, windows['rviz'])
    _x11.XFlush(dpy)


def main():
    display_name = os.environ.get('DISPLAY', ':10').encode()
    dpy = _x11.XOpenDisplay(display_name)
    if not dpy:
        print(f'ERROR: No se pudo abrir el display {display_name.decode()}')
        return

    root = _x11.XDefaultRootWindow(dpy)

    atom_net_wm_name = _x11.XInternAtom(dpy, b'_NET_WM_NAME', False)
    atom_utf8        = _x11.XInternAtom(dpy, b'UTF8_STRING',  False)

    _x11.XSelectInput(dpy, root, SubstructureNotifyMask | StructureNotifyMask)
    _x11.XFlush(dpy)

    attrs = XWindowAttributes()
    _x11.XGetWindowAttributes(dpy, root, ctypes.byref(attrs))
    total_w, total_h = attrs.width, attrs.height
    ratio = GUI_RATIO

    print(f'xephyr_resize: buscando ventanas en {display_name.decode()} ({total_w}x{total_h})...')
    windows = {}
    for attempt in range(60):
        windows = find_windows(dpy, root, atom_net_wm_name, atom_utf8)
        if 'gui' in windows and 'rviz' in windows:
            break
        time.sleep(0.5)

    if len(windows) < 2:
        print(f'xephyr_resize: WARN — solo encontradas: {list(windows.keys())}')
    else:
        print(f'xephyr_resize: listo — aplicando layout {total_w}x{total_h}, ratio={ratio:.1%}')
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
            print(f'xephyr_resize: resize → {total_w}x{total_h}')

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
