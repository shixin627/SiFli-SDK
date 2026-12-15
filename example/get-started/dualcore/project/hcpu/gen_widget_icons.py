#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate the face widget strip's service icons (Raycast-style app tiles).

Each icon is a rounded-square tile in the service's colour with a white glyph,
drawn here from vector shapes (signed distance fields, 4x4 supersampling) so no
image library or third-party artwork is needed. The glyphs are generic symbols
(a pull request, an issue ring, a ticket, a checkbox ...), not brand logos.

Writes:
  src/hcpu/gui_apps/face_widget/face_widget_icons.c   LVGL v8 TRUE_COLOR_ALPHA
      (RGB565 + 8-bit alpha, LV_COLOR_16_SWAP = 0), one lv_img_dsc_t per icon
  --png DIR   optional previews (for review only, not used by the build)

usage: python gen_widget_icons.py [--png DIR]
"""
import argparse
import math
import os
import struct
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_C = os.path.join(HERE, "..", "..", "src", "hcpu", "gui_apps", "face_widget", "face_widget_icons.c")

SIZE = 44
RADIUS = 11
SS = 4  # supersampling per axis


def hexrgb(h):
    return ((h >> 16) & 255, (h >> 8) & 255, h & 255)


# ---------------------------------------------------------------- SDF shapes
# Each returns signed distance in pixels (negative = inside).

def sd_round_rect(x, y, cx, cy, hw, hh, r):
    qx = abs(x - cx) - (hw - r)
    qy = abs(y - cy) - (hh - r)
    ox, oy = max(qx, 0.0), max(qy, 0.0)
    return math.hypot(ox, oy) + min(max(qx, qy), 0.0) - r


def sd_circle(x, y, cx, cy, r):
    return math.hypot(x - cx, y - cy) - r


def sd_ring(x, y, cx, cy, r, w):
    return abs(math.hypot(x - cx, y - cy) - r) - w / 2


def sd_segment(x, y, ax, ay, bx, by, w):
    px, py = x - ax, y - ay
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, (px * dx + py * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - dx * t, py - dy * t) - w / 2


def sd_polyline(x, y, pts, w):
    return min(sd_segment(x, y, *pts[i], *pts[i + 1], w) for i in range(len(pts) - 1))


def sd_ellipse(x, y, cx, cy, rx, ry, rot=0.0):
    c, s = math.cos(rot), math.sin(rot)
    dx, dy = x - cx, y - cy
    u, v = dx * c + dy * s, -dx * s + dy * c
    k = math.hypot(u / rx, v / ry)
    return (k - 1.0) * min(rx, ry)


def sd_diamond(x, y, cx, cy, r):
    return (abs(x - cx) + abs(y - cy) - r) / math.sqrt(2)


def union(*ds):
    return min(ds)


def subtract(a, b):
    return max(a, -b)


# ---------------------------------------------------------------- icons
# glyph(x, y) -> list of (sdf, (r,g,b)) layers painted over the tile, in order.

WHITE = (255, 255, 255)


def g_github(x, y):
    s = 2.6
    left = union(sd_ring(x, y, 15, 13, 3.6, s), sd_ring(x, y, 15, 31, 3.6, s),
                 sd_segment(x, y, 15, 16.6, 15, 27.4, s))
    right = union(sd_ring(x, y, 29, 31, 3.6, s),
                  sd_polyline(x, y, [(29, 27.4), (29, 18), (27, 15), (21, 15)], s),
                  sd_polyline(x, y, [(24, 12), (21, 15), (24, 18)], s))
    return [(union(left, right), WHITE)]


def g_linear(x, y):
    ring = sd_ring(x, y, 22, 22, 10, 2.8)
    half = subtract(sd_circle(x, y, 22, 22, 6.5), sd_round_rect(x, y, 15.5, 22, 6.5, 8, 0))
    return [(union(ring, half), WHITE)]


def g_jira(x, y):
    return [(union(subtract(sd_diamond(x, y, 18, 22, 8), sd_diamond(x, y, 18, 22, 4.2)),
                   subtract(sd_diamond(x, y, 26, 22, 8), sd_diamond(x, y, 26, 22, 4.2))), WHITE)]


def g_todoist(x, y):
    box = abs(sd_round_rect(x, y, 22, 22, 10, 10, 3.5)) - 1.4
    check = sd_polyline(x, y, [(16.5, 22.5), (20.5, 26.5), (28, 17.5)], 3.0)
    return [(union(box, check), WHITE)]


def g_calendar(x, y):
    band = sd_round_rect(x, y, 22, 4, 30, 11, 0)  # the top of the tile; its corners clip it
    dots = min(sd_circle(x, y, 15 + 7 * i, 24 + 7 * j, 2.2) for i in range(3) for j in range(2))
    return [(band, hexrgb(0xFF3B30)), (dots, hexrgb(0x3A3A3C))]


def g_timer(x, y):
    ring = sd_ring(x, y, 22, 24, 10.5, 2.8)
    crown = sd_segment(x, y, 19, 10.5, 25, 10.5, 2.8)
    stem = sd_segment(x, y, 22, 10.5, 22, 13.5, 2.8)
    hand = sd_segment(x, y, 22, 24, 26.5, 18.5, 2.8)
    return [(union(ring, crown, stem, hand), WHITE)]


def g_weather(x, y):
    sun = sd_circle(x, y, 27, 16, 6.5)
    cloud = union(sd_circle(x, y, 17, 27, 6), sd_circle(x, y, 24, 24, 7.5),
                  sd_round_rect(x, y, 22, 30, 12, 4, 4))
    return [(sun, hexrgb(0xFFD60A)), (cloud, WHITE)]


def g_music(x, y):
    heads = union(sd_ellipse(x, y, 16.5, 30, 4.2, 3.2, -0.4), sd_ellipse(x, y, 28.5, 27, 4.2, 3.2, -0.4))
    stems = union(sd_segment(x, y, 20, 29, 20, 13, 2.4), sd_segment(x, y, 32, 26, 32, 10, 2.4))
    beam = sd_polyline(x, y, [(20, 13.5), (32, 10.5)], 4.2)
    return [(union(heads, stems, beam), WHITE)]


def g_unread(x, y):
    bubble = union(sd_round_rect(x, y, 22, 20, 12, 9, 5),
                   sd_polyline(x, y, [(15, 27), (13.5, 33), (21, 28)], 2.6))
    return [(bubble, WHITE)]


def g_cpu(x, y):
    chip = abs(sd_round_rect(x, y, 22, 22, 9, 9, 2.5)) - 1.3
    core = sd_round_rect(x, y, 22, 22, 3.5, 3.5, 1)
    pins = min(min(sd_segment(x, y, 17 + 5 * i, 8.5, 17 + 5 * i, 12.5, 2.2),
                   sd_segment(x, y, 17 + 5 * i, 31.5, 17 + 5 * i, 35.5, 2.2),
                   sd_segment(x, y, 8.5, 17 + 5 * i, 12.5, 17 + 5 * i, 2.2),
                   sd_segment(x, y, 31.5, 17 + 5 * i, 35.5, 17 + 5 * i, 2.2)) for i in range(3))
    return [(union(chip, core, pins), WHITE)]


def g_check(x, y):
    return [(sd_polyline(x, y, [(14.5, 22.5), (20, 28), (30, 16)], 3.4), WHITE)]


def g_alert(x, y):
    return [(union(sd_segment(x, y, 22, 12, 22, 25, 3.6), sd_circle(x, y, 22, 31.5, 2.3)), WHITE)]


# name -> (tile colour, glyph). Names match the card "icon" field.
ICONS = {
    "github": (0x24292F, g_github),
    "linear": (0x5E6AD2, g_linear),
    "jira": (0x0052CC, g_jira),
    "todoist": (0xE44332, g_todoist),
    "calendar": (0xFFFFFF, g_calendar),
    "timer": (0xFF9F0A, g_timer),
    "weather": (0x0A84FF, g_weather),
    "music": (0xFF2D55, g_music),
    "unread": (0xBF5AF2, g_unread),
    "cpu": (0x636366, g_cpu),
    "check": (0x30D158, g_check),
    "x": (0xFF453A, g_alert),
}


def render(tile, glyph):
    px = []
    for j in range(SIZE):
        for i in range(SIZE):
            acc = [0.0, 0.0, 0.0, 0.0]
            for sj in range(SS):
                for si in range(SS):
                    x = i + (si + 0.5) / SS
                    y = j + (sj + 0.5) / SS
                    a = 1.0 if sd_round_rect(x, y, SIZE / 2, SIZE / 2, SIZE / 2, SIZE / 2, RADIUS) <= 0 else 0.0
                    if a == 0.0:
                        continue
                    r, g, b = hexrgb(tile)
                    for d, col in glyph(x, y):
                        if d <= 0:
                            r, g, b = col
                    acc[0] += r
                    acc[1] += g
                    acc[2] += b
                    acc[3] += 1
            n = SS * SS
            alpha = acc[3] / n
            if acc[3]:
                rgb = tuple(int(round(c / acc[3])) for c in acc[:3])
            else:
                rgb = (0, 0, 0)
            px.append((rgb, int(round(alpha * 255))))
    return px


def rgb565(r, g, b):
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


def write_png(path, px):
    raw = b""
    for j in range(SIZE):
        raw += b"\0" + b"".join(bytes((*rgb, a)) for rgb, a in px[j * SIZE:(j + 1) * SIZE])

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", SIZE, SIZE, 8, 6, 0, 0, 0)) \
        + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    open(path, "wb").write(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--png", help="also write PNG previews to this directory")
    args = ap.parse_args()

    out = [
        "/* Generated by project/hcpu/gen_widget_icons.py — do not edit by hand.",
        " * Face widget strip service icons: %dx%d LV_IMG_CF_TRUE_COLOR_ALPHA" % (SIZE, SIZE),
        " * (RGB565 little-endian + 8-bit alpha). */",
        '#include "lvgl.h"',
        '#include "face_widget_icons.h"',
        "",
    ]
    names = []
    for name, (tile, glyph) in ICONS.items():
        px = render(tile, glyph)
        if args.png:
            os.makedirs(args.png, exist_ok=True)
            write_png(os.path.join(args.png, "wgt_%s.png" % name), px)
        data = bytearray()
        for (r, g, b), a in px:
            c = rgb565(r, g, b)
            data += bytes((c & 0xFF, c >> 8, a))
        out.append("static const uint8_t s_%s_map[] = {" % name)
        for k in range(0, len(data), 24):
            out.append("    " + ", ".join("0x%02x" % v for v in data[k:k + 24]) + ",")
        out.append("};")
        out.append("static const lv_img_dsc_t s_%s = {" % name)
        out.append("    .header.cf = LV_IMG_CF_TRUE_COLOR_ALPHA,")
        out.append("    .header.always_zero = 0,")
        out.append("    .header.w = %d," % SIZE)
        out.append("    .header.h = %d," % SIZE)
        out.append("    .data_size = %d," % len(data))
        out.append("    .data = s_%s_map," % name)
        out.append("};")
        out.append("")
        names.append(name)
    out.append("const lv_img_dsc_t *face_widget_icon(const char *name)")
    out.append("{")
    out.append("    if (name == NULL)")
    out.append("        return NULL;")
    for name in names:
        out.append('    if (strcmp(name, "%s") == 0)' % name)
        out.append("        return &s_%s;" % name)
    out.append("    return NULL;")
    out.append("}")
    out.insert(3, "#include <string.h>")
    with open(OUT_C, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(out) + "\n")
    print("wrote", os.path.normpath(OUT_C), "(%d icons)" % len(names))


if __name__ == "__main__":
    main()
