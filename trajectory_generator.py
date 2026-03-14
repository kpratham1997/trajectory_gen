#!/usr/bin/env python3

import math


# --------------------------------
# Utility transform (rotation + translation)
# --------------------------------
def transform(cx, cy, yaw, dx, dy):

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    x = cx + dx * cos_yaw - dy * sin_yaw
    y = cy + dx * sin_yaw + dy * cos_yaw

    return x, y


# -----------------------------
# Square
# -----------------------------
def generate_square(cx, cy, cz, yaw, size, points_per_edge=20):

    wps = []

    half = size / 2

    corners = [
        (-half, -half),
        ( half, -half),
        ( half,  half),
        (-half,  half),
        (-half, -half)
    ]

    for i in range(len(corners) - 1):

        x0, y0 = corners[i]
        x1, y1 = corners[i + 1]

        for j in range(points_per_edge):

            u = j / points_per_edge

            dx = x0 + (x1 - x0) * u
            dy = y0 + (y1 - y0) * u

            x, y = transform(cx, cy, yaw, dx, dy)

            wps.append((x, y, cz))

    wps.insert(0, (cx, cy, cz))
    return wps


# -----------------------------
# Circle
# -----------------------------
def generate_circle(cx, cy, cz, yaw, radius, points=80):

    wps = []

    for i in range(points + 1):

        u = i / points
        t = 2 * math.pi * u

        dx = radius * math.cos(t)
        dy = radius * math.sin(t)

        x, y = transform(cx, cy, yaw, dx, dy)

        wps.append((x, y, cz))

    wps.insert(0, (cx, cy, cz))
    return wps


# -----------------------------
# Spiral
# -----------------------------
def generate_spiral(cx, cy, cz, yaw, radius, turns=3, points_per_turn=30):

    wps = []

    total_points = int(points_per_turn * turns)

    for i in range(total_points + 1):

        u = i / total_points
        t = turns * 2 * math.pi * u

        r = radius * u

        dx = r * math.cos(t)
        dy = r * math.sin(t)

        x, y = transform(cx, cy, yaw, dx, dy)

        wps.append((x, y, cz))

    wps.insert(0, (cx, cy, cz))
    return wps


# -----------------------------
# Figure 8
# -----------------------------
def generate_figure8(cx, cy, cz, yaw, size, points=120):

    wps = []

    a = size / 2

    for i in range(points + 1):

        u = i / points
        t = 2 * math.pi * u

        dx = a * math.sin(t)
        dy = a * math.sin(t) * math.cos(t)

        x, y = transform(cx, cy, yaw, dx, dy)

        wps.append((x, y, cz))

    wps.insert(0, (cx, cy, cz))
    return wps


# -----------------------------
# Helix
# -----------------------------
def generate_helix(cx, cy, cz, yaw, radius, height=5.0, turns=3, points_per_turn=30):

    wps = []

    total_points = int(points_per_turn * turns)

    for i in range(total_points + 1):

        u = i / total_points
        t = turns * 2 * math.pi * u

        dx = radius * math.cos(t)
        dy = radius * math.sin(t)

        # PX4 NED → subtract height to go UP
        z = cz - height * u

        x, y = transform(cx, cy, yaw, dx, dy)

        wps.append((x, y, z))

    wps.insert(0, (cx, cy, cz))
    return wps


# -----------------------------
# Lawnmower
# -----------------------------
def generate_lawnmower(cx, cy, cz, yaw, width=10, length=10, rows=6):

    wps = []

    row_spacing = width / rows

    for i in range(rows + 1):

        y_offset = -width / 2 + i * row_spacing

        if i % 2 == 0:
            x_start = -length / 2
            x_end = length / 2
        else:
            x_start = length / 2
            x_end = -length / 2

        for u in [0.0, 1.0]:

            dx = x_start + (x_end - x_start) * u
            dy = y_offset

            x, y = transform(cx, cy, yaw, dx, dy)

            wps.append((x, y, cz))

    wps.insert(0, (cx, cy, cz))
    return wps
