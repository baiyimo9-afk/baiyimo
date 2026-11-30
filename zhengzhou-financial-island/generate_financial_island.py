#!/usr/bin/env python3
"""
Zhengzhou Financial Island (龙湖金融岛) urban-design massing model.

Run:
  /path/to/blender --background --python generate_financial_island.py

Coordinate system:
  +X east, +Y north, +Z up, units = meters.
  Origin (0,0) is the N–S canal axis between the east and west islands,
  at lon=113.72774 E, lat=34.81376 N (WGS84).
"""

from __future__ import annotations

import json
import math
import os
import random
import sys
from pathlib import Path

import bpy
import bmesh
from mathutils import Vector, Matrix, Euler
from mathutils.geometry import tessellate_polygon

# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------
ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data" / "model_source.json"
RENDERS = ROOT / "renders"
BLEND_OUT = ROOT / "zhengzhou-financial-island.blend"
GLB_OUT = ROOT / "zhengzhou-financial-island.glb"

# ---------------------------------------------------------------------------
# Documented planning constants
# ---------------------------------------------------------------------------
INNER_COUNT = 20
OUTER_COUNT = 22
INNER_H = 60.0
OUTER_H = 100.0
COMMERCIAL_H = 21.0
ISLAND_TOP = 2.0
WATER_Z = 0.0
MAINLAND_TOP = 1.4
ROAD_Z_ISLAND = 2.12
ROAD_Z_MAIN = 1.55

# Typical generic footprints (along-ring, radial) in meters
INNER_FOOT = (60.0, 42.0)
OUTER_FOOT = (72.0, 48.0)

SEED = 20260304  # opening date of the island, for stable jitter

# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def clean_ring(pts):
    pts = [(float(p[0]), float(p[1])) for p in pts]
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = pts[:-1]
    # drop consecutive duplicates
    out = []
    for p in pts:
        if not out or (abs(out[-1][0] - p[0]) > 1e-6 or abs(out[-1][1] - p[1]) > 1e-6):
            out.append(p)
    return out


def signed_area(pts):
    pts = clean_ring(pts)
    a = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        a += x1 * y2 - x2 * y1
    return 0.5 * a


def ensure_ccw(pts):
    pts = clean_ring(pts)
    if signed_area(pts) < 0:
        pts = list(reversed(pts))
    return pts


def ensure_cw(pts):
    pts = clean_ring(pts)
    if signed_area(pts) > 0:
        pts = list(reversed(pts))
    return pts


def point_in_ring(x, y, pts):
    """Ray-cast even-odd test. pts need not be closed."""
    pts = clean_ring(pts)
    inside = False
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            den = (y2 - y1) or 1e-18
            xinters = (x2 - x1) * (y - y1) / den + x1
            if x < xinters:
                inside = not inside
    return inside


def dist_point_seg(px, py, ax, ay, bx, by):
    abx, aby = bx - ax, by - ay
    t = 0.0
    denom = abx * abx + aby * aby
    if denom > 1e-12:
        t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / denom))
    qx, qy = ax + t * abx, ay + t * aby
    return math.hypot(px - qx, py - qy)


def dist_to_ring(x, y, pts):
    pts = clean_ring(pts)
    n = len(pts)
    d = 1e18
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        d = min(d, dist_point_seg(x, y, x1, y1, x2, y2))
    return d


def ring_length(pts):
    pts = clean_ring(pts)
    n = len(pts)
    return sum(math.hypot(pts[(i + 1) % n][0] - pts[i][0],
                          pts[(i + 1) % n][1] - pts[i][1]) for i in range(n))


def offset_ring(pts, dist):
    """Miter offset. Positive dist goes to the left of the edge (inward for CCW)."""
    pts = clean_ring(pts)
    n = len(pts)
    out = []
    for i in range(n):
        x0, y0 = pts[(i - 1) % n]
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]

        def left_n(ax, ay, bx, by):
            vx, vy = bx - ax, by - ay
            L = math.hypot(vx, vy) or 1.0
            return (-vy / L, vx / L)

        n1x, n1y = left_n(x0, y0, x1, y1)
        n2x, n2y = left_n(x1, y1, x2, y2)
        bx, by = n1x + n2x, n1y + n2y
        sl = math.hypot(bx, by)
        if sl < 1e-8:
            nx, ny = n1x, n1y
            out.append((x1 + nx * dist, y1 + ny * dist))
            continue
        bisx, bisy = bx / sl, by / sl
        d = bisx * n1x + bisy * n1y
        if abs(d) < 0.2:
            d = 0.2 if d >= 0 else -0.2
        # cap extreme miters
        scale = dist / d
        if abs(scale) > abs(dist) * 6:
            scale = math.copysign(abs(dist) * 6, scale)
        out.append((x1 + bisx * scale, y1 + bisy * scale))
    return out


def resample_closed(pts, spacing):
    pts = clean_ring(pts)
    n = len(pts)
    segs = []
    total = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        L = math.hypot(x2 - x1, y2 - y1)
        segs.append((x1, y1, x2, y2, L, total))
        total += L
    if total < 1e-6:
        return []
    npts = max(3, int(round(total / spacing)))
    step = total / npts
    out = []
    si = 0
    acc_target = 0.0
    for k in range(npts):
        acc_target = k * step
        while si < len(segs) - 1 and segs[si][5] + segs[si][4] < acc_target - 1e-9:
            si += 1
        x1, y1, x2, y2, L, acc = segs[si]
        t = 0.0 if L < 1e-9 else (acc_target - acc) / L
        t = max(0.0, min(1.0, t))
        dx, dy = x2 - x1, y2 - y1
        ang = math.atan2(dy, dx)
        out.append((x1 + t * dx, y1 + t * dy, ang, acc_target))
    return out


def rect_corners(cx, cy, length, depth, angle):
    """Rectangle centered at (cx,cy). length along angle, depth perpendicular."""
    ca, sa = math.cos(angle), math.sin(angle)
    # local x along tangent, local y to the left
    hx, hy = length * 0.5, depth * 0.5
    local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    pts = []
    for lx, ly in local:
        pts.append((cx + lx * ca - ly * sa, cy + lx * sa + ly * ca))
    return pts


def poly_centroid(pts):
    pts = clean_ring(pts)
    a = signed_area(pts)
    if abs(a) < 1e-8:
        return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
    cx = cy = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        c = x1 * y2 - x2 * y1
        cx += (x1 + x2) * c
        cy += (y1 + y2) * c
    return (cx / (6 * a), cy / (6 * a))


# ---------------------------------------------------------------------------
# Blender mesh / material helpers
# ---------------------------------------------------------------------------

def new_collection(name, parent=None):
    col = bpy.data.collections.new(name)
    if parent is None:
        bpy.context.scene.collection.children.link(col)
    else:
        parent.children.link(col)
    return col


def link_obj(obj, col):
    col.objects.link(obj)
    return obj


def mesh_from_pydata(name, verts, faces, col, z_offset=0.0):
    me = bpy.data.meshes.new(name)
    if z_offset:
        verts = [(v[0], v[1], v[2] + z_offset) if len(v) == 3 else (v[0], v[1], z_offset) for v in verts]
    me.from_pydata(verts, [], faces)
    me.update()
    obj = bpy.data.objects.new(name, me)
    link_obj(obj, col)
    return obj


def mesh_region(name, outer, holes, z, col, height=0.0):
    """Filled 2D region (outer CCW, holes CW) optionally extruded by height."""
    outer = ensure_ccw(outer)
    holes = [ensure_cw(h) for h in holes if h and len(clean_ring(h)) >= 3]
    rings = [outer] + holes
    vecs = [[Vector((p[0], p[1], z)) for p in ring] for ring in rings]
    try:
        tris = tessellate_polygon(vecs)
    except Exception as e:
        print("tessellate failed for", name, e)
        tris = []
    verts = [v.to_tuple() for ring in vecs for v in ring]
    faces = [tuple(t) for t in tris if len(t) == 3 and len(set(t)) == 3]
    if not faces:
        # fallback: single outer ngon, no holes
        verts = [(p[0], p[1], z) for p in outer]
        faces = [tuple(range(len(verts)))]
    obj = mesh_from_pydata(name, verts, faces, col)
    if height and abs(height) > 1e-6:
        extrude_object(obj, height)
    return obj


def extrude_object(obj, height):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.faces.ensure_lookup_table()
    # only top faces (normal +Z)
    tops = [f for f in bm.faces if f.normal.z > 0.3]
    if not tops:
        tops = list(bm.faces)
    res = bmesh.ops.extrude_face_region(bm, geom=tops)
    verts = [g for g in res["geom"] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=verts, vec=(0, 0, height))
    # recalculate
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()


def mesh_prism(name, base_pts, z0, height, col):
    base = clean_ring(base_pts)
    if signed_area(base) < 0:
        base = list(reversed(base))
    n = len(base)
    verts = [(p[0], p[1], z0) for p in base] + [(p[0], p[1], z0 + height) for p in base]
    faces = [tuple(range(n))]  # bottom (will flip later if needed)
    faces.append(tuple(range(n, 2 * n)[::-1] if False else reversed(range(n, 2 * n))))
    # actually top should be CCW when viewed from above: same order as base
    faces = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    for i in range(n):
        j = (i + 1) % n
        # outward sides: i -> top_i -> top_j -> j (CCW when viewed from outside)
        faces.append((i, n + i, n + j, j))
    return mesh_from_pydata(name, verts, faces, col)


def mesh_box(name, cx, cy, cz, sx, sy, sz, yaw, col):
    """Box with center at (cx,cy) and bottom at cz, size sx along yaw, sy perp, height sz."""
    pts = rect_corners(cx, cy, sx, sy, yaw)
    return mesh_prism(name, pts, cz, sz, col)


def path_to_strip_mesh(name, pts, width, z, col, height=0.18, end_cap=True):
    if len(pts) < 2:
        return None
    half = width * 0.5
    left, right = [], []
    n = len(pts)
    for i in range(n):
        if i == 0:
            dx, dy = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
        elif i == n - 1:
            dx, dy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
        else:
            dx, dy = pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1]
        L = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / L, dx / L
        left.append((pts[i][0] + nx * half, pts[i][1] + ny * half))
        right.append((pts[i][0] - nx * half, pts[i][1] - ny * half))
    ring = left + list(reversed(right))
    return mesh_prism(name, ring, z, height, col)


def arch_bridge_mesh(name, p0, p1, width, rise, z_deck, col, thickness=0.8):
    """Shallow box-girder arch (坦拱) from p0 to p1."""
    x0, y0 = p0
    x1, y1 = p1
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length
    nx, ny = -uy, ux
    segs = 24
    half = width * 0.5
    verts = []
    # two decks (bottom and top of girder) along the arch
    for i in range(segs + 1):
        t = i / segs
        # parabolic arch: z = 4*rise*t*(1-t)
        s = 4.0 * t * (1.0 - t)
        px = x0 + dx * t
        py = y0 + dy * t
        z = z_deck + rise * s
        for side in (-1, 1):
            verts.append((px + nx * half * side, py + ny * half * side, z))
            verts.append((px + nx * half * side, py + ny * half * side, z - thickness))
    # verts layout per station: Ltop, Lbot, Rtop, Rbot  (wait I did Ltop, Lbot for side -1 then R)
    # per i: (-1 top, -1 bot, +1 top, +1 bot)
    faces = []
    def vid(i, k):
        return i * 4 + k
    for i in range(segs):
        # top
        faces.append((vid(i, 0), vid(i + 1, 0), vid(i + 1, 2), vid(i, 2)))
        # bottom
        faces.append((vid(i, 1), vid(i, 3), vid(i + 1, 3), vid(i + 1, 1)))
        # left
        faces.append((vid(i, 0), vid(i, 1), vid(i + 1, 1), vid(i + 1, 0)))
        # right
        faces.append((vid(i, 2), vid(i + 1, 2), vid(i + 1, 3), vid(i, 3)))
    # end caps
    faces.append((vid(0, 0), vid(0, 2), vid(0, 3), vid(0, 1)))
    faces.append((vid(segs, 0), vid(segs, 1), vid(segs, 3), vid(segs, 2)))
    return mesh_from_pydata(name, verts, faces, col)


def assign_mat(obj, mat):
    if obj.data.materials:
        obj.data.materials[0] = mat
    else:
        obj.data.materials.append(mat)


def make_mat(name, color, roughness=0.5, metallic=0.0, specular=0.5,
             ior=1.45, transmission=0.0, emission=None):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    out.location = (400, 0)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (0, 0)
    bsdf.inputs["Base Color"].default_value = (*color, 1.0) if len(color) == 3 else tuple(color)
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Metallic"].default_value = metallic
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = specular
    elif "Specular" in bsdf.inputs:
        bsdf.inputs["Specular"].default_value = specular
    if "IOR" in bsdf.inputs:
        bsdf.inputs["IOR"].default_value = ior
    # Blender 4.x uses Transmission Weight
    if "Transmission Weight" in bsdf.inputs:
        bsdf.inputs["Transmission Weight"].default_value = transmission
    elif "Transmission" in bsdf.inputs:
        bsdf.inputs["Transmission"].default_value = transmission
    if emission:
        col, strength = emission
        if "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (*col, 1.0)
            bsdf.inputs["Emission Strength"].default_value = strength
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    # Viewport color
    mat.diffuse_color = (*color[:3], 1.0)
    return mat


def make_glass_mat(name, color, roughness=0.12, metallic=0.35):
    # Massing "glass" — not physically transmissive (keeps GLB light and reads as curtain wall)
    return make_mat(name, color, roughness=roughness, metallic=metallic, specular=0.7)


# ---------------------------------------------------------------------------
# Scene reset
# ---------------------------------------------------------------------------

def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 96
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPENIMAGEDENOISE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.compression = 15
    scene.render.film_transparent = False
    scene.render.fps = 24
    # Color management
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = 0.15
    # World
    world = bpy.data.worlds.new("World")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    bg = nt.nodes.new("ShaderNodeBackground")
    # soft blue-grey sky
    bg.inputs["Color"].default_value = (0.55, 0.66, 0.80, 1)
    bg.inputs["Strength"].default_value = 1.0
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])
    return scene


# ---------------------------------------------------------------------------
# Data prep
# ---------------------------------------------------------------------------

def load_data():
    with open(DATA, "r", encoding="utf-8") as f:
        return json.load(f)


def prepare_buildings(data):
    west = data["rings"]["financial_island_west"]["pts"]
    east = data["rings"]["financial_island_east"]["pts"]
    used = []
    stations = []
    named_highrises = []

    def on_island(x, y):
        return point_in_ring(x, y, west) or point_in_ring(x, y, east)

    for b in data["buildings"]:
        cx, cy = b["centroid"]
        if not on_island(cx, cy):
            continue
        name = b.get("name") or ""
        is_station = (
            b.get("building") == "train_station"
            or "站" in name
            or name in ("金融岛南", "金融岛北", "金融岛西", "龙湖南", "龙湖北")
        )
        rec = {
            "name": name or f"osm_{b['osm_way']}",
            "pts": b["pts"],
            "centroid": (cx, cy),
            "area": b["area_m2"],
            "osm_way": b["osm_way"],
        }
        if is_station:
            rec["height"] = 16.0
            rec["kind"] = "station"
            stations.append(rec)
            used.append(rec)
            continue
        # high-rise if footprint is tower-like
        if b["area_m2"] >= 1500:
            # Classify by mid-radius at this bearing: closer to inner water -> inner ring.
            lake_c = (0.0, -40.0)
            ang = math.atan2(cy - lake_c[1], cx - lake_c[0])
            r_p = math.hypot(cx - lake_c[0], cy - lake_c[1])
            r_inner = ellipse_radius(ang, 375.0, 220.0)
            # outer shoreline radius: ray intersection with the home island ring
            home = west if point_in_ring(cx, cy, west) else east
            r_outer = ray_ring_radius(lake_c, ang, home) or 700.0
            mid = 0.5 * (r_inner + r_outer)
            if r_p >= mid:
                rec["ring"] = "outer"
                rec["height"] = OUTER_H
                rec["kind"] = "outer"
            else:
                rec["ring"] = "inner"
                rec["height"] = INNER_H
                rec["kind"] = "inner"
            named_highrises.append(rec)
            used.append(rec)
        else:
            rec["height"] = 21.0
            rec["kind"] = "low"
            used.append(rec)
    return used, stations, named_highrises, west, east



def ellipse_radius(ang, a, b):
    c, s = math.cos(ang), math.sin(ang)
    return 1.0 / math.sqrt((c / a) ** 2 + (s / b) ** 2)


def ray_ring_radius(origin, ang, ring):
    """Largest positive ray intersection with a closed ring."""
    ox, oy = origin
    dx, dy = math.cos(ang), math.sin(ang)
    pts = clean_ring(ring)
    rmax = None
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        sx, sy = x2 - x1, y2 - y1
        det = dx * (-sy) - (-sx) * dy
        if abs(det) < 1e-12:
            continue
        t = (x1 * (-sy) - (-sx) * y1) / det  # wrong; recompute properly
        # origin + t d = p1 + u s  => t d - u s = p1 - origin
        rx, ry = x1 - ox, y1 - oy
        det = dx * (-sy) - (-sx) * dy
        if abs(det) < 1e-12:
            continue
        t = (rx * (-sy) - (-sx) * ry) / det
        u = (dx * ry - dy * rx) / det
        if t > 0 and -0.001 <= u <= 1.001:
            rmax = t if rmax is None else max(rmax, t)
    return rmax


def inner_lake_distance(x, y):
    """Approx distance to the inner-lake / canal water edge.
    Inner lake modelled as ellipse centre (0, -40), a=375, b=220,
    plus north/south canal slots.
    """
    # distance to ellipse (approx: scale to unit circle)
    cx, cy = 0.0, -40.0
    a, b = 375.0, 220.0
    dx, dy = (x - cx) / a, (y - cy) / b
    r = math.hypot(dx, dy)
    # approximate world-space distance to ellipse boundary
    # along the ray from centre
    if r < 1e-6:
        return min(a, b)
    # point in "ellipse units", boundary is 1; scale by average radius along that ray
    ang = math.atan2(y - cy, x - cx)
    r_b = 1.0 / math.sqrt((math.cos(ang) / a) ** 2 + (math.sin(ang) / b) ** 2)
    r_p = math.hypot(x - cx, y - cy)
    # If inside the ellipse, distance is r_b - r_p; outside, we also consider canals
    d_ell = abs(r_p - r_b)
    # North canal: x ~ -50, y from 180 to 600, width ~63
    d_n = dist_point_seg(x, y, -50, 180, -75, 600) - 31.0
    # South canal: x ~ 55, y from -280 to -600, width ~99
    d_s = dist_point_seg(x, y, 60, -280, 15, -600) - 49.0
    ds = [d_ell]
    if d_n > -80:
        ds.append(abs(d_n) if d_n > 0 else abs(d_n))
    if d_s > -80:
        ds.append(abs(d_s) if d_s > 0 else abs(d_s))
    # if inside ellipse, d_ell already is distance to shore
    if r < 1.0:
        return d_ell
    return min(ds)


def generate_generic_slots(west, east, existing, ring, target, inward_from_outer, inward_from_inner):
    """Place generic footprints along a mid-ring, skipping existing buildings and canal mouths."""
    rng = random.Random(SEED + (1 if ring == "inner" else 2))
    # Build a centerline on each half-island by offsetting the outer ring inward
    slots = []
    for name, ring_pts in (("W", west), ("E", east)):
        pts = ensure_ccw(ring_pts)
        if ring == "outer":
            cl = offset_ring(pts, inward_from_outer)  # CCW inward
        else:
            cl = offset_ring(pts, inward_from_inner)
        # drop points that fell outside the island or too close to canal openings
        filtered = []
        for p in cl:
            if not point_in_ring(p[0], p[1], pts):
                continue
            # skip the north/south canal mouths (thin land tips)
            if abs(p[0]) < 90 and (p[1] > 420 or p[1] < -480):
                continue
            # skip if the centerline wandered into the inner lake
            if inner_lake_distance(p[0], p[1]) < (18 if ring == "outer" else 28):
                continue
            filtered.append(p)
        if len(filtered) < 8:
            filtered = cl
        # resample
        spacing = 18.0
        samples = resample_closed(filtered, spacing) if False else resample_openish(filtered, spacing)
        slots.extend((s[0], s[1], s[2], name) for s in samples)

    # Existing occupied radii
    occ = [(e["centroid"][0], e["centroid"][1]) for e in existing]
    min_sep = 88.0 if ring == "inner" else 100.0
    foot = INNER_FOOT if ring == "inner" else OUTER_FOOT

    # Pick well-spaced samples, preferring even distribution by angle
    # Sort by angle around inner-lake centre
    cx0, cy0 = 0.0, -40.0
    slots.sort(key=lambda s: math.atan2(s[1] - cy0, s[0] - cx0))

    # Greedy: walk around and take a point whenever far enough from chosen + existing
    chosen = []
    # first mark angles already taken
    def far_enough(x, y, bag):
        for ox, oy in bag:
            if math.hypot(x - ox, y - oy) < min_sep:
                return False
        return True

    bag = list(occ)
    # take candidates with a stride
    # we may need two passes
    for s in slots:
        if len(chosen) >= target:
            break
        x, y, ang, half = s
        if not far_enough(x, y, bag):
            continue
        # slight stable jitter
        jitter = rng.uniform(-4, 4)
        nx, ny = x + jitter * math.cos(ang + math.pi / 2), y + jitter * math.sin(ang + math.pi / 2)
        if not far_enough(nx, ny, bag):
            nx, ny = x, y
        fl = foot[0] * rng.uniform(0.92, 1.10)
        fd = foot[1] * rng.uniform(0.90, 1.08)
        chosen.append({
            "name": f"{ring}_{half}_{len(chosen)+1:02d}",
            "centroid": (nx, ny),
            "pts": rect_corners(nx, ny, fl, fd, ang),
            "height": INNER_H if ring == "inner" else OUTER_H,
            "kind": ring,
            "ring": ring,
            "angle": ang,
            "generic": True,
            "length": fl,
            "depth": fd,
        })
        bag.append((nx, ny))

    if len(chosen) < target:
        min_sep2 = min_sep * 0.82
        for s in slots:
            if len(chosen) >= target:
                break
            x, y, ang, half = s
            if not all(math.hypot(x - ox, y - oy) >= min_sep2 for ox, oy in bag):
                continue
            fl = foot[0] * rng.uniform(0.90, 1.08)
            fd = foot[1] * rng.uniform(0.88, 1.06)
            chosen.append({
                "name": f"{ring}_{half}_{len(chosen)+1:02d}",
                "centroid": (x, y),
                "pts": rect_corners(x, y, fl, fd, ang),
                "height": INNER_H if ring == "inner" else OUTER_H,
                "kind": ring,
                "ring": ring,
                "angle": ang,
                "generic": True,
                "length": fl,
                "depth": fd,
            })
            bag.append((x, y))

    return chosen


def resample_openish(pts, spacing):
    """Resample a (possibly broken) polyline; if first~last, treat closed."""
    if len(pts) < 2:
        return []
    closed = math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 40
    ring = clean_ring(pts)
    if closed:
        return resample_closed(ring, spacing)
    # open
    total = 0.0
    segs = []
    for i in range(len(ring) - 1):
        x1, y1 = ring[i]
        x2, y2 = ring[i + 1]
        L = math.hypot(x2 - x1, y2 - y1)
        segs.append((x1, y1, x2, y2, L, total))
        total += L
    if total < spacing:
        return []
    npts = max(2, int(total / spacing))
    step = total / npts
    out = []
    si = 0
    for k in range(npts):
        acc_target = k * step + step * 0.5
        if acc_target >= total:
            break
        while si < len(segs) - 1 and segs[si][5] + segs[si][4] < acc_target:
            si += 1
        x1, y1, x2, y2, L, acc = segs[si]
        t = 0.0 if L < 1e-9 else (acc_target - acc) / L
        t = max(0.0, min(1.0, t))
        dx, dy = x2 - x1, y2 - y1
        ang = math.atan2(dy, dx)
        out.append((x1 + t * dx, y1 + t * dy, ang, acc_target))
    return out


# ---------------------------------------------------------------------------
# Build the model
# ---------------------------------------------------------------------------


def make_normals_consistent():
    # Use bmesh to avoid edit-mode context issues in background mode
    n = 0
    for obj in list(bpy.data.objects):
        if obj.type != "MESH" or obj.data is None:
            continue
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        # Flip any face whose normal points roughly toward the mesh centroid (inward)
        bm.faces.ensure_lookup_table()
        if not bm.faces:
            bm.free()
            continue
        # Do not volume-flip: thin road/ribbon meshes have unreliable signed volume
        # and were being inverted, appearing black in Cycles.
        bm.normal_update()
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.update()
        n += 1
    print("recalculated normals on", n, "meshes")


def build(scene, data):
    rng = random.Random(SEED)

    mats = {
        "water": make_mat("Water", (0.05, 0.16, 0.20), roughness=0.06, specular=0.95, ior=1.33),
        "grass": make_mat("Grass", (0.35, 0.45, 0.22), roughness=0.85),
        "island_pave": make_mat("IslandPave", (0.62, 0.58, 0.50), roughness=0.75),
        "soil": make_mat("Soil", (0.42, 0.36, 0.28), roughness=0.9),
        "road": make_mat("Road", (0.18, 0.18, 0.19), roughness=0.7),
        "bridge": make_mat("Bridge", (0.45, 0.45, 0.46), roughness=0.45, metallic=0.15),
        "steel": make_mat("Steel", (0.32, 0.34, 0.36), roughness=0.28, metallic=0.7),
        "glass_inner": make_glass_mat("GlassInner", (0.55, 0.66, 0.74), roughness=0.14, metallic=0.38),
        "glass_outer": make_glass_mat("GlassOuter", (0.40, 0.52, 0.62), roughness=0.12, metallic=0.42),
        "glass_warm": make_glass_mat("GlassWarm", (0.62, 0.58, 0.52), roughness=0.16, metallic=0.30),
        "solid_apt": make_mat("Apartment", (0.58, 0.56, 0.52), roughness=0.45, metallic=0.08),
        "commercial": make_mat("Commercial", (0.72, 0.70, 0.66), roughness=0.4, metallic=0.08),
        "concrete": make_mat("Concrete", (0.55, 0.54, 0.51), roughness=0.7),
        "station": make_mat("Station", (0.50, 0.52, 0.54), roughness=0.5, metallic=0.15),
        "trunk": make_mat("Trunk", (0.25, 0.18, 0.10), roughness=0.9),
        "canopy": make_mat("Canopy", (0.22, 0.35, 0.16), roughness=0.85),
        "plaza": make_mat("Plaza", (0.70, 0.68, 0.62), roughness=0.65),
    }

    col_root = new_collection("ZhengzhouFinancialIsland")
    col_land = new_collection("Land", col_root)
    col_water = new_collection("Water", col_root)
    col_road = new_collection("Roads", col_root)
    col_bridge = new_collection("Bridges", col_root)
    col_inner = new_collection("InnerRing_60m", col_root)
    col_outer = new_collection("OuterRing_100m", col_root)
    col_comm = new_collection("LakesideCommercial_21m", col_root)
    col_ctx = new_collection("Context", col_root)
    col_veg = new_collection("Vegetation", col_root)
    col_cam = new_collection("Cameras", col_root)

    west = data["rings"]["financial_island_west"]["pts"]
    east = data["rings"]["financial_island_east"]["pts"]
    lake = data["rings"]["longhu_outer"]["pts"]
    islets = {k: v["pts"] for k, v in data["rings"].items()
              if k not in ("longhu_outer", "financial_island_west", "financial_island_east")}

    # ---- Water (filled lake, islands sit on top) ----
    water = mesh_region("Longhu_Water", lake, [], WATER_Z - 0.8, col_water, height=0.8)
    assign_mat(water, mats["water"])

    # ---- Mainland with lake hole ----
    # Bounding ground slightly larger than the lake bbox
    xs = [p[0] for p in lake]
    ys = [p[1] for p in lake]
    margin = 900
    ground = [
        (min(xs) - margin, min(ys) - margin),
        (max(xs) + margin, min(ys) - margin),
        (max(xs) + margin, max(ys) + margin),
        (min(xs) - margin, max(ys) + margin),
    ]
    mainland = mesh_region("Mainland", ground, [lake], 0.0, col_land, height=MAINLAND_TOP)
    assign_mat(mainland, mats["grass"])

    # ---- Islands ----
    for name, pts, col in (
        ("FinancialIsland_West", west, col_land),
        ("FinancialIsland_East", east, col_land),
    ):
        obj = mesh_region(name, pts, [], 0.0, col, height=ISLAND_TOP)
        assign_mat(obj, mats["island_pave"])

    # Outer-shore lawn is represented by the island paving plus tree line;
    # a boolean 'band' was skipped because hole tessellation produced flipped faces.

    for name, pts in islets.items():
        obj = mesh_region(name, pts, [], 0.0, col_land, height=1.6)
        assign_mat(obj, mats["grass"])

    # ---- Inner promenade + 21 m commercial ribbon ----
    # Offset inner shoreline (the island rings, but only the lake-facing parts)
    # We approximate the inner shoreline by offsetting each island polygon inward
    # until we are near the water, OR by walking the ring and keeping vertices
    # close to the inner lake.
    for tag, pts in (("W", west), ("E", east)):
        ring = ensure_ccw(pts)
        # vertices of the ring that face the inner water (close to inner lake/canal)
        inner_verts = []
        for p in ring:
            if inner_lake_distance(p[0], p[1]) < 18.0:
                inner_verts.append(p)
        if len(inner_verts) < 8:
            # fallback: take the half of verts closest to origin/lake centre
            scored = sorted(ring, key=lambda p: inner_lake_distance(p[0], p[1]))
            inner_verts = scored[: max(12, len(ring) // 2)]
            # restore original order
            flag = {id(p) if False else p for p in inner_verts}
            inner_verts = [p for p in ring if p in flag]

        # Build an ordered chain following the ring
        chain = [p for p in ring if inner_lake_distance(p[0], p[1]) < 22.0]
        if len(chain) < 6:
            continue
        # promenade: offset the chain inland (into the island)
        # Determine inland direction: toward the body of the island (away from lake centre)
        # We'll offset the open chain using segment normals pointing inland.
        promo_pts = offset_open_inland(chain, 8.0, ring)
        comm_inner = offset_open_inland(chain, 16.0, ring)
        comm_outer = offset_open_inland(chain, 48.0, ring)
        if len(promo_pts) >= 2:
            promo = path_to_strip_mesh(f"Promenade_{tag}", promo_pts, 14.0, ISLAND_TOP + 0.04, col_land, height=0.10)
            if promo:
                assign_mat(promo, mats["plaza"])
        if len(comm_inner) >= 3 and len(comm_outer) >= 3:
            # Short segments avoid one self-intersecting ribbon (which produced black faces).
            nseg = min(len(comm_inner), len(comm_outer))
            for i in range(nseg - 1):
                quad = [comm_inner[i], comm_inner[i + 1], comm_outer[i + 1], comm_outer[i]]
                if abs(signed_area(quad)) < 30:
                    continue
                comm = mesh_prism(f"Commercial_{tag}_{i:03d}", quad, ISLAND_TOP, COMMERCIAL_H, col_comm)
                assign_mat(comm, mats["commercial"])

    # ---- Buildings ----
    used, stations, named_high, west, east = prepare_buildings(data)
    inner_exist = [b for b in used if b.get("ring") == "inner"]
    outer_exist = [b for b in used if b.get("ring") == "outer"]
    print(f"OSM on-island high-rises: inner={len(inner_exist)} outer={len(outer_exist)} stations={len(stations)}")

    need_inner = max(0, INNER_COUNT - len(inner_exist))
    need_outer = max(0, OUTER_COUNT - len(outer_exist))
    gen_inner = generate_generic_slots(west, east, used, "inner", need_inner, 0, 250)
    # after adding inner generic, avoid them when placing outer
    used_plus = used + gen_inner
    gen_outer = generate_generic_slots(west, east, used_plus, "outer", need_outer, 130, 0)
    print(f"Generic added: inner={len(gen_inner)} outer={len(gen_outer)}")

    # Style flags for some generic outer buildings: 4 hotel, 4 apartment
    hotel_idx = set()
    apt_idx = set()
    generics_outer = [b for b in gen_outer]
    # pick by even spread
    for i, b in enumerate(generics_outer):
        if len(hotel_idx) < 4 and i % 3 == 0:
            hotel_idx.add(id(b))
        elif len(apt_idx) < 4 and i % 3 == 1:
            apt_idx.add(id(b))

    def emit_building(rec, col, mat, z0=ISLAND_TOP):
        obj = mesh_prism(rec["name"], rec["pts"], z0, rec["height"], col)
        assign_mat(obj, mat)
        return obj

    for rec in used:
        kind = rec["kind"]
        if kind == "station":
            emit_building(rec, col_ctx, mats["station"])
        elif kind == "inner":
            emit_building(rec, col_inner, mats["glass_inner"])
        elif kind == "outer":
            emit_building(rec, col_outer, mats["glass_outer"])
        else:
            emit_building(rec, col_comm, mats["commercial"])

    for rec in gen_inner:
        emit_building(rec, col_inner, mats["glass_inner"])

    for rec in gen_outer:
        if id(rec) in hotel_idx:
            # podium
            cx, cy = rec["centroid"]
            ang = rec.get("angle", 0.0)
            podium = mesh_box(
                rec["name"] + "_podium",
                cx, cy, ISLAND_TOP,
                rec.get("length", 72) + 10, rec.get("depth", 48) + 8,
                8.0, ang, col_outer,
            )
            assign_mat(podium, mats["concrete"])
            rec2 = dict(rec)
            rec2["height"] = OUTER_H - 8.0
            rec2["name"] = rec["name"]
            emit_building(rec2, col_outer, mats["glass_warm"], z0=ISLAND_TOP + 8.0)
            # simple crown
            crown = mesh_box(
                rec["name"] + "_crown",
                cx, cy, ISLAND_TOP + OUTER_H,
                rec.get("length", 72) * 0.7, rec.get("depth", 48) * 0.7,
                4.0, ang, col_outer,
            )
            assign_mat(crown, mats["steel"])
        elif id(rec) in apt_idx:
            emit_building(rec, col_outer, mats["solid_apt"])
        else:
            emit_building(rec, col_outer, mats["glass_outer"])

    # ---- Roads (skip tunnels) ----
    road_i = 0
    for rd in data["roads"]:
        if rd.get("tunnel"):
            continue
        pts = rd["pts"]
        if len(pts) < 2:
            continue
        # skip very short fragments
        if rd.get("length_m", 0) < 8:
            continue
        hw = rd.get("highway") or ""
        width = {
            "trunk": 24.0,
            "primary": 20.0,
            "secondary": 18.0,
            "tertiary": 14.0,
            "unclassified": 10.0,
            "service": 8.0,
            "residential": 10.0,
            "footway": 4.0,
            "path": 3.0,
            "cycleway": 4.0,
        }.get(hw, 12.0)
        # island vs mainland z
        mid = pts[len(pts) // 2]
        on_isl = point_in_ring(mid[0], mid[1], west) or point_in_ring(mid[0], mid[1], east)
        z = ROAD_Z_ISLAND if on_isl else ROAD_Z_MAIN
        if rd.get("bridge"):
            z = max(z, 6.5)
            obj = path_to_strip_mesh(f"BridgeDeck_{rd['osm_way']}", pts, width + 2.0, z, col_bridge, height=0.7)
            if obj:
                assign_mat(obj, mats["bridge"])
            # simple piers if long enough and over water
            if rd.get("length_m", 0) > 40:
                add_piers(pts, width, z, col_bridge, mats["concrete"])
        else:
            obj = path_to_strip_mesh(f"Road_{rd['osm_way']}", pts, width, z, col_road, height=0.16)
            if obj:
                assign_mat(obj, mats["road"])
        road_i += 1
    print("roads/bridges emitted:", road_i)

    # ---- Documented canal pedestrian arches (南 122 m, 北 85 m) ----
    # South canal ~ Y=-500, X from ~18 to 117 (gap ~99 m). Place a 122 m span slightly longer than water.
    south = arch_bridge_mesh(
        "SouthCanal_PedestrianBridge_122m",
        (-5, -500), (117, -500),
        width=8.0, rise=7.5, z_deck=8.5, col=col_bridge, thickness=0.9,
    )
    assign_mat(south, mats["steel"])
    north = arch_bridge_mesh(
        "NorthCanal_PedestrianBridge_85m",
        (-95, 355), (0, 355),
        width=8.0, rise=6.0, z_deck=8.5, col=col_bridge, thickness=0.9,
    )
    assign_mat(north, mats["steel"])

    # ---- Simplified residential / context massing on nearby mainland ----
    add_context_fabric(lake, west, east, islets, col_ctx, mats, rng)

    # ---- Trees ----
    add_trees(west, east, islets, lake, col_veg, mats, rng)

    # ---- Consistent outward normals (avoids black backfaces in Cycles) ----
    make_normals_consistent()

    # ---- Lights ----
    sun = bpy.data.lights.new("Sun", "SUN")
    sun.energy = 6.5
    sun.angle = math.radians(0.53)
    sun.color = (1.0, 0.96, 0.88)
    sun_obj = bpy.data.objects.new("Sun", sun)
    # Afternoon sun from SW, elevation ~48°
    sun_obj.rotation_euler = Euler((math.radians(42), math.radians(0), math.radians(40)), "XYZ")
    link_obj(sun_obj, col_cam)
    # fill
    fill = bpy.data.lights.new("Fill", "AREA")
    fill.energy = 1500
    fill.size = 400
    fill.color = (0.75, 0.82, 0.95)
    fill_obj = bpy.data.objects.new("Fill", fill)
    fill_obj.location = (-600, 1400, 900)
    fill_obj.rotation_euler = Euler((math.radians(60), 0, math.radians(-20)), "XYZ")
    link_obj(fill_obj, col_cam)

    # ---- Cameras ----
    target = bpy.data.objects.new("LookAt", None)
    target.location = (0, -40, 20)
    link_obj(target, col_cam)

    cameras = {}
    def add_cam(key, name, loc, lens, typ="PERSP", ortho_scale=None, look=(0, -40, 20)):
        cam = bpy.data.cameras.new(name)
        cam.type = typ
        cam.lens = lens
        cam.clip_start = 1.0
        cam.clip_end = 20000
        if typ == "ORTHO" and ortho_scale:
            cam.ortho_scale = ortho_scale
        obj = bpy.data.objects.new(name, cam)
        obj.location = loc
        link_obj(obj, col_cam)
        # aim
        dx, dy, dz = look[0] - loc[0], look[1] - loc[1], look[2] - loc[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz) or 1
        # track-to -Z, up Y
        obj.rotation_euler = Vector((dx, dy, dz)).to_track_quat("-Z", "Y").to_euler()
        cameras[key] = obj
        return obj

    # 1 aerial / plan-like (slightly oblique ortho-ish, north up)
    # True plan: camera looks down world -Z, image-up is world +Y (north).
    cam = bpy.data.cameras.new("CAM_Aerial")
    cam.type = "ORTHO"
    cam.ortho_scale = 5200
    cam.clip_start = 1.0
    cam.clip_end = 20000
    obj = bpy.data.objects.new("CAM_Aerial", cam)
    obj.location = (80, -80, 3600)
    obj.rotation_euler = (0, 0, 0)  # look toward -Z, up = +Y = north
    link_obj(obj, col_cam)
    cameras["aerial"] = obj
    # 2 oblique from southeast
    add_cam(
        "oblique_se", "CAM_Oblique_SE",
        loc=(1650, -1650, 920),
        lens=35, look=(0, -20, 30),
    )
    # 3 oblique from northwest
    add_cam(
        "oblique_nw", "CAM_Oblique_NW",
        loc=(-1700, 1500, 880),
        lens=35, look=(0, -40, 30),
    )
    # 4 closer island view from south-southwest
    add_cam(
        "close", "CAM_IslandClose",
        loc=(420, -980, 260),
        lens=35, look=(20, -40, 30),
    )

    return cameras


def offset_open_inland(chain, dist, island_ring):
    """Offset an open chain toward the interior of island_ring."""
    if len(chain) < 2:
        return chain
    out = []
    n = len(chain)
    for i in range(n):
        if i == 0:
            dx, dy = chain[1][0] - chain[0][0], chain[1][1] - chain[0][1]
        elif i == n - 1:
            dx, dy = chain[-1][0] - chain[-2][0], chain[-1][1] - chain[-2][1]
        else:
            dx, dy = chain[i + 1][0] - chain[i - 1][0], chain[i + 1][1] - chain[i - 1][1]
        L = math.hypot(dx, dy) or 1.0
        # both normals
        n1 = (-dy / L, dx / L)
        n2 = (dy / L, -dx / L)
        # pick the one whose test point stays inside the island (inland)
        best = None
        for nx, ny in (n1, n2):
            tx, ty = chain[i][0] + nx * dist, chain[i][1] + ny * dist
            if point_in_ring(tx, ty, island_ring):
                best = (tx, ty)
                break
        if best is None:
            # still emit a conservative point
            tx, ty = chain[i][0] + n1[0] * dist, chain[i][1] + n1[1] * dist
            best = (tx, ty)
        out.append(best)
    return out


def add_piers(pts, width, z, col, mat):
    if len(pts) < 2:
        return
    # place 1–3 piers along mid-span if the midpoint is not on land — skip complexity;
    # just a couple of rectangular piers at 1/3 and 2/3 for longer decks
    length = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))
    if length < 60:
        return
    for frac in (0.35, 0.65):
        acc = 0.0
        for i in range(len(pts) - 1):
            dx, dy = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
            L = math.hypot(dx, dy)
            if acc + L >= frac * length:
                t = (frac * length - acc) / (L or 1)
                x = pts[i][0] + t * dx
                y = pts[i][1] + t * dy
                pier = mesh_box(f"Pier_{id(pts)}_{frac}", x, y, WATER_Z, 2.4, min(width, 8), max(z - WATER_Z, 4), math.atan2(dy, dx), col)
                assign_mat(pier, mat)
                break
            acc += L


def add_context_fabric(lake, west, east, islets, col, mats, rng):
    """Schematic unlabeled mid-rise housing south of the lake, plus a few
    larger generic masses where mainland development is clearly present."""
    # South residential band, typical slab housing
    # Place rows in the area south of the south shore, avoiding water.
    count = 0
    for cx in range(-1100, 1200, 90):
        for cy in range(-2100, -700, 70):
            if point_in_ring(cx, cy, lake):
                continue
            # keep a setback from the shoreline
            if dist_to_ring(cx, cy, lake) < 40:
                continue
            # skip the canal-adjacent road corridors roughly (south canal around x=40)
            if abs(cx - 40) < 40 and cy > -2000:
                continue
            if rng.random() < 0.35:
                continue  # leave some open courtyards
            yaw = math.radians(90 if rng.random() < 0.7 else 0)
            sx, sy = 48 + rng.uniform(-6, 8), 14 + rng.uniform(-2, 3)
            h = 18 + rng.choice([0, 0, 3, 6])
            obj = mesh_box(f"ContextHousing_{count}", cx, cy, MAINLAND_TOP, sx, sy, h, yaw, col)
            assign_mat(obj, mats["concrete"])
            count += 1
            if count > 220:
                break
        if count > 220:
            break
    print("context housing slabs:", count)

    # A few larger generic office/institutional masses on the north shore (unlabeled)
    north_masses = [
        # (cx, cy, sx, sy, h, yaw_deg) — positions read from satellite grid, unlabeled
        (250, 760, 80, 60, 24, 10),
        (360, 750, 70, 50, 28, 5),
        (430, 780, 55, 45, 22, 0),
        (620, 720, 70, 55, 32, -20),
        (700, 700, 60, 50, 36, -15),
        (740, 640, 55, 45, 28, -30),
        (-200, 820, 90, 50, 20, 0),
        (80, 1400, 70, 50, 40, 0),   # offices further north from OSM cluster area
        (200, 1650, 80, 55, 42, 10),
        (300, 1650, 75, 55, 42, 10),
        (220, 1550, 70, 50, 36, 10),
        (320, 1550, 70, 50, 36, 10),
        (534, -1247, 160, 120, 24, 15),  # 如意坊 area (south), simplified mass
    ]
    for i, (cx, cy, sx, sy, h, yaw) in enumerate(north_masses):
        # only place if on mainland (not in water, not on financial island)
        if point_in_ring(cx, cy, west) or point_in_ring(cx, cy, east):
            continue
        if point_in_ring(cx, cy, lake) and dist_to_ring(cx, cy, lake) > 30:
            # inside lake polygon but maybe on a peninsula — still ok if not water-only
            # skip if clearly in open water (far from shore AND not near known land)
            if dist_to_ring(cx, cy, lake) > 80:
                continue
        obj = mesh_box(f"ContextMass_{i}", cx, cy, MAINLAND_TOP, sx, sy, h, math.radians(yaw), col)
        assign_mat(obj, mats["concrete"])


def add_trees(west, east, islets, lake, col, mats, rng):
    # Share a low-poly tree prototype and instance it
    def make_tree_proto():
        # trunk
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=6,
                              radius1=0.45, radius2=0.28, depth=3.2)
        for v in bm.verts:
            v.co.z += 1.6
        bmesh.ops.create_icosphere(bm, subdivisions=1, radius=2.4)
        for v in bm.verts:
            if v.co.z > 2.5:
                v.co.z += 2.2
                v.co.x *= 1.15
                v.co.y *= 1.15
        me = bpy.data.meshes.new("TreeProto")
        bm.to_mesh(me)
        bm.free()
        # materials: two slots is hard without facesets; use a single canopy-leaning mat
        return me

    # Simpler: two meshes (trunk + canopy) as one object via prisms / ico
    # Place unique objects but very low-poly, or use collection instance
    proto_col = new_collection("TreePrototype", col)
    trunk = mesh_prism("TreeTrunk",
                       [(0.4, 0), (0.2, 0.35), (-0.2, 0.35), (-0.4, 0), (-0.2, -0.35), (0.2, -0.35)],
                       0, 4.0, proto_col)
    assign_mat(trunk, mats["trunk"])
    # canopy icosphere
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=1, radius=3.2)
    for v in bm.verts:
        v.co.z += 6.2
    me = bpy.data.meshes.new("TreeCanopy")
    bm.to_mesh(me)
    bm.free()
    canopy = bpy.data.objects.new("TreeCanopy", me)
    col.objects.link(canopy)
    assign_mat(canopy, mats["canopy"])
    # hide proto below ground; instances share the mesh + materials
    trunk.location = (0, 0, -80)
    canopy.location = (0, 0, -80)

    # Build a parent empty and use instance collection? Easier: join isn't needed;
    # just add scaled copies with bpy.data.objects.new linked to same meshes (instancing)
    def place_tree(x, y, z, scale, i):
        t = bpy.data.objects.new(f"Trunk_{i}", trunk.data)
        t.location = (x, y, z)
        t.scale = (scale, scale, scale * rng.uniform(0.85, 1.15))
        col.objects.link(t)
        c = bpy.data.objects.new(f"Canopy_{i}", canopy.data)
        c.location = (x, y, z)
        s = scale * rng.uniform(0.85, 1.2)
        c.scale = (s, s, s * rng.uniform(0.9, 1.15))
        col.objects.link(c)

    i = 0
    # Inner promenade trees
    for tag, pts in (("W", west), ("E", east)):
        ring = ensure_ccw(pts)
        chain = [p for p in ring if inner_lake_distance(p[0], p[1]) < 22]
        if len(chain) < 4:
            continue
        promo = offset_open_inland(chain, 10.0, ring)
        samples = resample_openish(promo, 22.0)
        for s in samples:
            if rng.random() < 0.2:
                continue
            place_tree(s[0], s[1], ISLAND_TOP, rng.uniform(0.85, 1.15), i)
            i += 1
        # outer shoreline trees
        outer_s = resample_closed(offset_ring(ring, 18.0), 28.0)
        for s in outer_s:
            if not point_in_ring(s[0], s[1], ring):
                continue
            if inner_lake_distance(s[0], s[1]) < 40:
                continue
            if rng.random() < 0.25:
                continue
            place_tree(s[0], s[1], ISLAND_TOP, rng.uniform(0.9, 1.25), i)
            i += 1

    # islet trees
    for name, pts in islets.items():
        samples = resample_closed(ensure_ccw(pts), 22.0)
        # also a few interior
        cx, cy = poly_centroid(pts)
        place_tree(cx, cy, 1.6, 1.2, i)
        i += 1
        for s in samples:
            if rng.random() < 0.4:
                continue
            if not point_in_ring(s[0], s[1], pts):
                # pull inward
                continue
            place_tree(s[0], s[1], 1.6, rng.uniform(0.7, 1.2), i)
            i += 1

    # mainland shore trees (sparse)
    shore = resample_closed(ensure_ccw(lake), 55.0)
    for s in shore:
        # place just outside the water
        ang = s[2] + math.pi / 2
        # check a point slightly outside
        # lake is CCW so left is inward (water). Right is mainland.
        x = s[0] - 18 * math.cos(ang)
        y = s[1] - 18 * math.sin(ang)
        if point_in_ring(x, y, lake):
            x = s[0] + 18 * math.cos(ang)
            y = s[1] + 18 * math.sin(ang)
        if point_in_ring(x, y, lake):
            continue
        if rng.random() < 0.45:
            continue
        place_tree(x, y, MAINLAND_TOP, rng.uniform(0.9, 1.4), i)
        i += 1
        if i > 900:
            break
    print("tree instances (trunk+canopy pairs counted in i):", i)


# ---------------------------------------------------------------------------
# Export + render
# ---------------------------------------------------------------------------

def export_glb():
    # select all mesh objects
    bpy.ops.object.select_all(action="DESELECT")
    for obj in bpy.data.objects:
        if obj.type == "MESH":
            obj.select_set(True)
            # apply scale/location not required if we export with apply
    RENDERS.mkdir(parents=True, exist_ok=True)
    kwargs = dict(
        filepath=str(GLB_OUT),
        export_format="GLB",
        export_apply=True,
        export_texcoords=True,
        export_normals=True,
        export_materials="EXPORT",
        export_cameras=False,
        export_lights=False,
        export_yup=True,
        export_extras=False,
    )
    # Blender 4.5 may use slightly different kw names; fall back if needed
    try:
        bpy.ops.export_scene.gltf(**kwargs)
    except TypeError as e:
        print("gltf export kwargs retry:", e)
        # minimal set
        bpy.ops.export_scene.gltf(filepath=str(GLB_OUT), export_format="GLB")
    print("GLB written", GLB_OUT, "size", GLB_OUT.stat().st_size if GLB_OUT.exists() else 0)
    # index.html in this directory loads GLB_OUT directly.


def render_views(scene, cameras):
    RENDERS.mkdir(parents=True, exist_ok=True)
    plan = [
        ("aerial", "01_aerial.png"),
        ("oblique_se", "02_oblique_southeast.png"),
        ("oblique_nw", "03_oblique_northwest.png"),
        ("close", "04_island_close.png"),
    ]
    for key, fname in plan:
        scene.camera = cameras[key]
        path = RENDERS / fname
        scene.render.filepath = str(path)
        print("Rendering", key, "->", path)
        bpy.ops.render.render(write_still=True)
        print("  exists", path.exists(), "size", path.stat().st_size if path.exists() else 0)


def save_blend():
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND_OUT))
    print("BLEND written", BLEND_OUT, "size", BLEND_OUT.stat().st_size if BLEND_OUT.exists() else 0)


def main():
    print("=" * 60)
    print("Generating Zhengzhou Financial Island massing model")
    print("Data:", DATA)
    print("=" * 60)
    data = load_data()
    scene = reset_scene()
    cameras = build(scene, data)
    # stats
    nmesh = sum(1 for o in bpy.data.objects if o.type == "MESH")
    nverts = sum(len(o.data.vertices) for o in bpy.data.objects if o.type == "MESH")
    nfaces = sum(len(o.data.polygons) for o in bpy.data.objects if o.type == "MESH")
    print(f"Scene stats: mesh_objects={nmesh} verts={nverts} faces={nfaces}")
    save_blend()
    if os.environ.get("SKIP_EXPORT") != "1":
        export_glb()
    if os.environ.get("SKIP_RENDER") != "1":
        render_views(scene, cameras)
    print("DONE")


if __name__ == "__main__":
    main()
