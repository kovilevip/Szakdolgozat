import os
import math
import xml.etree.ElementTree as ET
import traci


def load_potholes(pothole_file):
    """Beolvassa a kátyúkat az XML fájlból (támogatja a lat/lon és az x/y formátumot is)."""
    potholes = []
    if os.path.exists(pothole_file):
        tree = ET.parse(pothole_file)
        root = tree.getroot()
        for p in root.findall('pothole'):
            if 'lat' in p.attrib and 'lon' in p.attrib:
                lat = float(p.attrib['lat'])
                lon = float(p.attrib['lon'])
                x, y = traci.simulation.convertGeo(lon, lat, fromGeo=True)
            else:
                x = float(p.attrib['x'])
                y = float(p.attrib['y'])

            potholes.append({
                'id': p.attrib['id'],
                'x': x,
                'y': y,
                'radius': float(p.attrib.get('radius', 0.5))
            })
        print(f"Betöltve {len(potholes)} db kátyú az XML-ből.")
    else:
        print(f"Figyelem: A {pothole_file} fájl nem található!")
    return potholes


def draw_potholes(potholes):
    """Kirajzolja a kátyúkat a SUMO GUI felületén körökként."""
    for p in potholes:
        traci.poi.add(
            poiID=p['id'],
            x=p['x'],
            y=p['y'],
            color=(0, 255, 255, 255),
            poiType="pothole",
            layer=100
        )


def point_to_segment_dist(px, py, x1, y1, x2, y2):
    """Kiszámítja egy pont (px, py) legrövidebb távolságát egy szakasztól."""
    dx = x2 - x1
    dy = y2 - y1
    if dx == 0 and dy == 0:
        return math.hypot(px - x1, py - y1)

    t = ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))

    closest_x = x1 + t * dx
    closest_y = y1 + t * dy
    return math.hypot(px - closest_x, py - closest_y)


def get_signed_segment_offset(px, py, x1, y1, x2, y2):
    """
    Előjeles oldalirányú eltérés és távolság a haladási irányú (x1, y1) -> (x2, y2) szakasztól.
    Pozitív: BAL oldal, Negatív: JOBB oldal.
    """
    dx = x2 - x1
    dy = y2 - y1
    seg_len = math.hypot(dx, dy)

    if seg_len == 0:
        return 0.0, math.hypot(px - x1, py - y1)

    cross_product = dx * (py - y1) - dy * (px - x1)
    t = ((px - x1) * dx + (py - y1) * dy) / (seg_len ** 2)
    t = max(0.0, min(1.0, t))

    closest_x = x1 + t * dx
    closest_y = y1 + t * dy
    dist = math.hypot(px - closest_x, py - closest_y)

    sign = 1.0 if cross_product >= 0 else -1.0
    return sign * dist, dist


def _estimate_segment_curvature(shape, seg_idx):
    """Becsüli a sáv előjeles görbületét (rad/m) az adott szakasznál."""
    if len(shape) < 3:
        return 0.0

    i0 = max(0, seg_idx - 1)
    i1 = min(len(shape) - 2, seg_idx + 1)
    if i0 == i1:
        return 0.0

    v1x = shape[i0 + 1][0] - shape[i0][0]
    v1y = shape[i0 + 1][1] - shape[i0][1]
    v2x = shape[i1 + 1][0] - shape[i1][0]
    v2y = shape[i1 + 1][1] - shape[i1][1]

    len1 = math.hypot(v1x, v1y)
    len2 = math.hypot(v2x, v2y)
    if len1 < 1e-3 or len2 < 1e-3:
        return 0.0

    ang1 = math.atan2(v1y, v1x)
    ang2 = math.atan2(v2y, v2x)
    d_ang = (ang2 - ang1 + math.pi) % (2.0 * math.pi) - math.pi
    kappa = d_ang / (0.5 * (len1 + len2))
    return kappa


def assign_potholes_to_lanes(potholes, d_min=5.0, d_max=20.0):
    """
    Meghatározza minden kátyú sávját, irányvektorait, görbületét és sávon belüli pozícióját.
    """
    all_lanes = [lane for lane in traci.lane.getIDList() if not lane.startswith(":")]

    for p in potholes:
        best_lane = None
        min_dist = float('inf')
        best_signed_offset = 0.0
        best_seg = ((0.0, 0.0), (1.0, 0.0))
        best_curvature = 0.0

        for lane_id in all_lanes:
            shape = traci.lane.getShape(lane_id)
            for i in range(len(shape) - 1):
                x1, y1 = shape[i]
                x2, y2 = shape[i + 1]
                signed_offset, dist = get_signed_segment_offset(p['x'], p['y'], x1, y1, x2, y2)
                if dist < min_dist:
                    min_dist = dist
                    best_lane = lane_id
                    best_signed_offset = signed_offset
                    best_seg = ((x1, y1), (x2, y2))
                    best_curvature = _estimate_segment_curvature(shape, i)

        p['lane_id'] = best_lane
        p['signed_offset'] = best_signed_offset
        p['curvature'] = best_curvature

        # Út egységvektorai (előre és balra) a kátyúnál
        dx = best_seg[1][0] - best_seg[0][0]
        dy = best_seg[1][1] - best_seg[0][1]
        seg_len = math.hypot(dx, dy)
        if seg_len > 0:
            fx, fy = dx / seg_len, dy / seg_len
        else:
            fx, fy = 1.0, 0.0

        p['forward_vec'] = (fx, fy)
        p['left_vec'] = (-fy, fx)

        if best_lane:
            lane_width = traci.lane.getWidth(best_lane)
            # 0.0 = legjobboldal, 0.5 = sáv közepe, 1.0 = legbaloldal
            normalized_pos = (best_signed_offset / lane_width) + 0.5
            normalized_pos = max(0.0, min(1.0, normalized_pos))
            p['normalized_pos'] = normalized_pos
            p['stop_dist'] = d_min + normalized_pos * (d_max - d_min)
        else:
            p['normalized_pos'] = 0.5
            p['stop_dist'] = d_min

        oldal_nev = "BAL" if best_signed_offset > 0 else "JOBB"
        print(
            f"📌 {p['id']} -> Sáv: '{best_lane}', Oldal: {oldal_nev} "
            f"(norm: {p['normalized_pos']:.2f}), Görbület: {best_curvature:+.3f}"
        )