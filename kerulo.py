import os
import json
import math
import random
import pandas as pd
import traci
from katyu_kezelo import point_to_segment_dist

# Párosítások: kátyú referencia ID -> ívcsalád előtag
KATYU_SPLINE_MAP = {
    "katyu_1": "esztergom1",
    "katyu_2": "vaskapu_le_1",
    "katyu_3": "vaskapu_le_2",
    "katyu_4": "esztergom2",
    "katyu_5": "esztergom4_1",
    "katyu_6": "esztergom4_2",
    "katyu_7": "esztergom4_3",
    "katyu_8": "esztergom5_1",
    "katyu_9": "esztergom5_2",
}

elkerulo_autok = {}
elkerult_katyuk = {}
varakozo_autok = {}          # Kátyú előtt a szembesávra várakozó autók: {veh_id: pothole_id}
elsobbseget_ado_autok = set()  # Már megkezdett kikerülésnek elsőbbséget adó szembejövők


def load_splines(valos_utvonalak):
    """Beolvassa a valos_utvonalak listában megadott CSV fájlokat SUMO (X, Y) koordinátákra."""
    splines = []
    for route in valos_utvonalak:
        csv_file = route['file']
        if not os.path.exists(csv_file):
            print(f"⚠️ Figyelem: Nem található a spline CSV fájl: {csv_file}")
            continue

        try:
            df = pd.read_csv(csv_file)
            if 'Latitude' not in df.columns and 'latitude' not in df.columns and 'x' not in df.columns and 'X' not in df.columns:
                df.columns = ['Timestamp', 'Latitude', 'Longitude', 'Altitude', 'Speed', 'Course', 'Accuracy']
            df.columns = [col.lower() for col in df.columns]

            raw_points = []
            for _, row in df.iterrows():
                if 'x' in df.columns and 'y' in df.columns:
                    raw_points.append((float(row['x']), float(row['y'])))
                elif 'latitude' in df.columns and 'longitude' in df.columns:
                    x, y = traci.simulation.convertGeo(float(row['longitude']), float(row['latitude']), fromGeo=True)
                    raw_points.append((x, y))

            # Duplikált pontok szűrése és ívhossz (cum_dist) számítása
            points = []
            cum_dist = [0.0]
            total_s = 0.0
            for pt in raw_points:
                if not points:
                    points.append(pt)
                else:
                    seg = math.hypot(pt[0] - points[-1][0], pt[1] - points[-1][1])
                    if seg > 1e-4:
                        total_s += seg
                        points.append(pt)
                        cum_dist.append(total_s)

            if len(points) >= 2:
                splines.append({
                    'id': route['id'],
                    'points': points,
                    'cum_dist': cum_dist
                })
        except Exception as e:
            print(f"❌ Hiba a(z) {csv_file} beolvasásakor: {e}")

    print(f"〰️ Összesen {len(splines)} db spline görbe betöltve.")
    return splines


def _belongs_to_family(spline_id, prefix):
    """Eldönti, hogy egy spline az adott ívcsaládhoz tartozik-e."""
    return spline_id == prefix or spline_id.startswith(prefix + "_")


def _to_local_pothole_frame(points, ref_x, ref_y, fwd_vec, left_vec):
    """Átváltja a világkoordinátás görbét a kátyúhoz rögzített (előre, balra) helyi koordinátákra."""
    fx, fy = fwd_vec
    lx, ly = left_vec
    local_pts = []
    for x, y in points:
        dx = x - ref_x
        dy = y - ref_y
        ds = dx * fx + dy * fy
        dl = dx * lx + dy * ly
        local_pts.append((ds, dl))
    return local_pts


def _from_local_pothole_frame(local_pts, target_x, target_y, fwd_vec, left_vec):
    """Visszaalakítja és ráforgatja a helyi görbét egy új kátyú pozíciójára és útirányára."""
    fx, fy = fwd_vec
    lx, ly = left_vec
    world_pts = []
    cum_dist = [0.0]
    total_s = 0.0

    for idx, (ds, dl) in enumerate(local_pts):
        wx = target_x + ds * fx + dl * lx
        wy = target_y + ds * fy + dl * ly
        world_pts.append((wx, wy))
        if idx > 0:
            total_s += math.hypot(wx - world_pts[-2][0], wy - world_pts[-2][1])
            cum_dist.append(total_s)

    return world_pts, cum_dist


def prepare_pothole_avoidance_plans(potholes, splines, ref_cache_file="katyu_referenciak.json"):
    """
    1. Rögzíti/betölti a 9 referencia-kátyú (katyu_1..9) helyi profilját és ívcsaládját.
    2. Ha a kátyú az eredeti felvételi helyén van (< 25 m), az eredeti ívcsaládot használja;
       ha máshol van a térképen, ráforgatja a leginkább hasonló referencia ívcsaládját.
    """
    references = {}
    if os.path.exists(ref_cache_file):
        try:
            with open(ref_cache_file, 'r', encoding='utf-8') as f:
                references = json.load(f)
        except Exception:
            references = {}

    updated_cache = False
    for p in potholes:
        pid = p['id']
        if pid in KATYU_SPLINE_MAP:
            prefix = KATYU_SPLINE_MAP[pid]
            family_splines = [sp for sp in splines if _belongs_to_family(sp['id'], prefix)]
            if not family_splines:
                continue

            min_raw_dist = min(
                math.hypot(pt[0] - p['x'], pt[1] - p['y'])
                for sp in family_splines for pt in sp['points']
            )
            if min_raw_dist < 25.0:
                local_variants = []
                for sp in family_splines:
                    local_variants.append({
                        'id': sp['id'],
                        'local_pts': _to_local_pothole_frame(
                            sp['points'], p['x'], p['y'], p['forward_vec'], p['left_vec']
                        )
                    })

                references[pid] = {
                    'prefix': prefix,
                    'normalized_pos': p['normalized_pos'],
                    'curvature': p['curvature'],
                    'radius': p.get('radius', 0.5),
                    'variants': local_variants
                }
                updated_cache = True

    if updated_cache and references:
        with open(ref_cache_file, 'w', encoding='utf-8') as f:
            json.dump(references, f, indent=2, ensure_ascii=False)
        print(f"💾 Mentve {len(references)} db referencia-kátyú profil ({ref_cache_file}).")

    for p in potholes:
        pid = p['id']

        if pid in KATYU_SPLINE_MAP:
            prefix = KATYU_SPLINE_MAP[pid]
            family_splines = [sp for sp in splines if _belongs_to_family(sp['id'], prefix)]
            if family_splines:
                min_raw_dist = min(
                    math.hypot(pt[0] - p['x'], pt[1] - p['y'])
                    for sp in family_splines for pt in sp['points']
                )
                if min_raw_dist < 25.0:
                    p['matched_ref'] = pid
                    p['assigned_splines'] = family_splines
                    print(
                        f"🔗 '{pid}' -> Közvetlen eredeti ívcsalád: '{prefix}' "
                        f"({len(family_splines)} db variáns)."
                    )
                    continue

        if not references:
            print(f"⚠️ '{pid}': Nincs elérhető referencia-profil a párosításhoz!")
            continue

        best_ref_id = None
        best_score = float('inf')
        for ref_id, ref_data in references.items():
            lat_diff = abs(p['normalized_pos'] - ref_data['normalized_pos'])
            curv_diff = abs(p['curvature'] - ref_data['curvature'])
            score = 1.0 * lat_diff + 5.0 * curv_diff
            if score < best_score:
                best_score = score
                best_ref_id = ref_id

        chosen_ref = references[best_ref_id]
        transformed_splines = []
        for var in chosen_ref['variants']:
            w_pts, c_dist = _from_local_pothole_frame(
                var['local_pts'], p['x'], p['y'], p['forward_vec'], p['left_vec']
            )
            transformed_splines.append({
                'id': var['id'],
                'points': w_pts,
                'cum_dist': c_dist
            })

        p['matched_ref'] = best_ref_id
        p['assigned_splines'] = transformed_splines
        print(
            f"🔗 '{pid}' -> Átforgatott referencia: '{best_ref_id}' "
            f"(család: '{chosen_ref['prefix']}', {len(transformed_splines)} db variáns)."
        )


def _interpolate_spline(spline, target_s):
    """Visszaadja az adott ívhosszhoz tartozó (x, y) pontot és a haladási irányszöget (fokban)."""
    pts = spline['points']
    dists = spline['cum_dist']

    if target_s <= 0.0:
        dx = pts[1][0] - pts[0][0]
        dy = pts[1][1] - pts[0][1]
        angle = math.degrees(math.atan2(dx, dy)) % 360.0
        return pts[0][0], pts[0][1], angle

    if target_s >= dists[-1]:
        dx = pts[-1][0] - pts[-2][0]
        dy = pts[-1][1] - pts[-2][1]
        seg_len = math.hypot(dx, dy)
        angle = math.degrees(math.atan2(dx, dy)) % 360.0
        # Továbbvetítés az utolsó szakasz irányában, hogy az utolsó lépésköz se rövidüljön le
        if seg_len > 0:
            overshoot = target_s - dists[-1]
            ux, uy = dx / seg_len, dy / seg_len
            return pts[-1][0] + overshoot * ux, pts[-1][1] + overshoot * uy, angle
        return pts[-1][0], pts[-1][1], angle

    for i in range(len(dists) - 1):
        if dists[i] <= target_s <= dists[i + 1]:
            seg_len = dists[i + 1] - dists[i]
            ratio = (target_s - dists[i]) / seg_len if seg_len > 0 else 0.0
            x = pts[i][0] + ratio * (pts[i + 1][0] - pts[i][0])
            y = pts[i][1] + ratio * (pts[i + 1][1] - pts[i][1])
            dx = pts[i + 1][0] - pts[i][0]
            dy = pts[i + 1][1] - pts[i][1]
            angle = math.degrees(math.atan2(dx, dy)) % 360.0
            return x, y, angle

    return pts[-1][0], pts[-1][1], 0.0


def _project_to_polyline(x, y, pts, cum_dist):
    """Rávetíti az autó helyzetét a görbére: visszaadja a görbe menti ívhosszt (s) és az oldaltávolságot."""
    best_s = 0.0
    min_perp = float('inf')

    for i in range(len(pts) - 1):
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        dx, dy = x2 - x1, y2 - y1
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq == 0:
            continue
        t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg_len_sq))
        proj_x = x1 + t * dx
        proj_y = y1 + t * dy
        perp = math.hypot(x - proj_x, y - proj_y)
        if perp < min_perp:
            min_perp = perp
            best_s = cum_dist[i] + t * math.sqrt(seg_len_sq)

    return best_s, min_perp


def _min_clearance_to_pothole(pts, pothole):
    """Szakasz-alapon számolja ki a görbe legkisebb távolságát a kátyú középpontjától."""
    min_d = float('inf')
    for i in range(len(pts) - 1):
        d = point_to_segment_dist(
            pothole['x'], pothole['y'],
            pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]
        )
        if d < min_d:
            min_d = d
    return min_d


def _pick_variant_for_pothole(veh_x, veh_y, pothole):
    """
    Ellenőrzi, hogy az autó elérte-e a kátyúhoz rendelt görbék belépési zónáját,
    és kiválaszt egy biztonságos variánst.
    """
    candidates = pothole.get('assigned_splines', [])
    if not candidates:
        return None, 0.0

    min_clearance = pothole.get('radius', 0.5) + 0.45
    safe_variants = []
    fallback_variants = []

    for sp in candidates:
        pts = sp['points']
        clearance = _min_clearance_to_pothole(pts, pothole)

        dx0 = pts[1][0] - pts[0][0]
        dy0 = pts[1][1] - pts[0][1]
        len0 = math.hypot(dx0, dy0)
        if len0 == 0:
            continue
        sp_fx, sp_fy = dx0 / len0, dy0 / len0

        along_from_start = (veh_x - pts[0][0]) * sp_fx + (veh_y - pts[0][1]) * sp_fy
        lat_from_start = abs(-(veh_x - pts[0][0]) * sp_fy + (veh_y - pts[0][1]) * sp_fx)

        start_s, perp_dist = _project_to_polyline(veh_x, veh_y, pts, sp['cum_dist'])

        if start_s >= sp['cum_dist'][-1] - 4.0:
            continue

        at_entry = (-3.0 <= along_from_start <= 8.0 and lat_from_start <= 3.5)
        on_curve = (0.0 <= start_s <= sp['cum_dist'][-1] * 0.55 and perp_dist <= 3.0)

        if at_entry or on_curve:
            entry_s = max(0.0, start_s)
            if clearance >= min_clearance:
                safe_variants.append((sp, entry_s))
            else:
                fallback_variants.append((clearance, sp, entry_s))

    if safe_variants:
        return random.choice(safe_variants)

    if fallback_variants:
        fallback_variants.sort(key=lambda item: item[0], reverse=True)
        _, best_sp, best_s = fallback_variants[0]
        return best_sp, best_s

    return None, 0.0


def _has_oncoming_traffic(veh_id, spline, start_s, maneuver_speed, pothole, vehicles):
    """
    Ellenőrzi, hogy a kikerülési manőver teljes időtartama alatt érkezik-e
    szemből másik jármű a konfliktuszónába.
    """
    pts = spline['points']
    total_s = spline['cum_dist'][-1]
    remaining_s = max(0.0, total_s - start_s)
    maneuver_time = (remaining_s / max(maneuver_speed, 4.0)) + 2.5

    # Görbe kezdő- és végpontjának irányvektorai
    fx_start, fy_start = pothole['forward_vec']
    lx_start, ly_start = pothole['left_vec']

    dx_end = pts[-1][0] - pts[-2][0]
    dy_end = pts[-1][1] - pts[-2][1]
    len_end = math.hypot(dx_end, dy_end)
    if len_end > 0:
        fx_end, fy_end = dx_end / len_end, dy_end / len_end
    else:
        fx_end, fy_end = fx_start, fy_start
    lx_end, ly_end = -fy_end, fx_end

    for other_id in vehicles:
        if other_id == veh_id:
            continue

        ox, oy = traci.vehicle.getPosition(other_id)
        o_angle = traci.vehicle.getAngle(other_id)
        o_speed = traci.vehicle.getSpeed(other_id)

        # Ha a szemközti autó is egy saját akadály előtt áll és várakozik, ne okozzunk holtpontot
        if other_id in varakozo_autok and o_speed < 0.2:
            continue

        ofx = math.sin(math.radians(o_angle))
        ofy = math.cos(math.radians(o_angle))

        # Szembejövő irány ellenőrzése (bezárt szög > 110 fok)
        if (ofx * fx_start + ofy * fy_start) > -0.35 and (ofx * fx_end + ofy * fy_end) > -0.35:
            continue

        # Helyzet a görbe belépési pontjához képest
        dx0 = ox - pts[0][0]
        dy0 = oy - pts[0][1]
        along_from_start = dx0 * fx_start + dy0 * fy_start

        # Ha a szembejövő már elhaladt a belépési pont mellett, már nem jelent veszélyt
        if along_from_start < -2.0:
            continue

        # Helyzet a görbe kilépési pontjához képest (mennyire van még a konfliktuszóna előtt)
        dx1 = ox - pts[-1][0]
        dy1 = oy - pts[-1][1]
        along_beyond_end = dx1 * fx_end + dy1 * fy_end
        lat_from_end = dx1 * lx_end + dy1 * ly_end
        lat_from_start = dx0 * lx_start + dy0 * ly_start

        # Csak az adott út szembesávjában haladó járműveket figyeljük (balra kb. 0..7.5 m)
        _, perp_to_spline = _project_to_polyline(ox, oy, pts, spline['cum_dist'])
        in_corridor = (
            perp_to_spline <= 6.5
            or (-1.0 <= lat_from_start <= 7.5)
            or (-1.0 <= lat_from_end <= 7.5)
        )
        if not in_corridor:
            continue

        # Előretekintési távolság a szembejövő sebessége alapján (legalább 13.9 m/s = 50 km/h-val számolva)
        lookahead_dist = max(o_speed, 13.9) * maneuver_time + 12.0
        if along_beyond_end <= lookahead_dist:
            return True

    return False


def _yield_to_active_avoidance(vehicles):
    """
    Ha egy autó már megkezdte a kikerülő ívet, a szemből érkező járműveket
    lelassítja és megállítja a konfliktuszóna előtt, amíg a manőver be nem fejeződik.
    """
    global elsobbseget_ado_autok
    currently_yielding = set()

    if elkerulo_autok:
        for other_id in vehicles:
            if other_id in elkerulo_autok:
                continue

            ox, oy = traci.vehicle.getPosition(other_id)
            o_angle = traci.vehicle.getAngle(other_id)
            o_speed = traci.vehicle.getSpeed(other_id)
            o_decel = traci.vehicle.getDecel(other_id)
            o_braking = (o_speed ** 2) / (2.0 * o_decel) if o_decel > 0 else 0.0

            ofx = math.sin(math.radians(o_angle))
            ofy = math.cos(math.radians(o_angle))

            must_stop = False
            best_target_speed = None

            for av_id, state in elkerulo_autok.items():
                sp = state['spline']
                pts = sp['points']
                dists = sp['cum_dist']
                cur_s = state['current_s']

                # Csak a kikerülő autó előtt lévő, még hátralévő ívszakaszt nézzük
                rem_pts = [pts[i] for i in range(len(pts)) if dists[i] >= cur_s - 2.0]
                if len(rem_pts) < 2:
                    rem_pts = pts[-2:]

                # A kikerülő autó irányvektora
                _, _, av_angle = _interpolate_spline(sp, cur_s)
                av_fx = math.sin(math.radians(av_angle))
                av_fy = math.cos(math.radians(av_angle))

                # Csak a szemből érkező járműveket állítjuk meg
                if (ofx * av_fx + ofy * av_fy) > -0.35:
                    continue

                # Távolság a szembejövő autótól a hátralévő ív pontjaiig
                min_forward_gap = float('inf')
                for rx, ry in rem_pts:
                    dx = rx - ox
                    dy = ry - oy
                    fwd = dx * ofx + dy * ofy
                    lat = abs(-dx * ofy + dy * ofx)
                    if fwd >= -2.0 and lat <= 4.0:
                        if fwd < min_forward_gap:
                            min_forward_gap = fwd

                stop_buffer = 8.0
                if min_forward_gap <= (stop_buffer + o_braking + 8.0):
                    currently_yielding.add(other_id)
                    if min_forward_gap <= stop_buffer:
                        must_stop = True
                    else:
                        safe_decel = max(o_decel * 0.85, 2.5)
                        v_cand = math.sqrt(max(0.0, 2.0 * safe_decel * (min_forward_gap - stop_buffer)))
                        if best_target_speed is None or v_cand < best_target_speed:
                            best_target_speed = v_cand

            if other_id in currently_yielding:
                if must_stop:
                    traci.vehicle.setSpeed(other_id, 0.0)
                elif best_target_speed is not None:
                    traci.vehicle.setSpeed(other_id, best_target_speed)

    # Azok a szembejövők, amelyek előtt már felszabadult az út, visszakapják a sebességüket
    for vid in list(elsobbseget_ado_autok):
        if vid not in currently_yielding and vid in vehicles and vid not in varakozo_autok:
            traci.vehicle.setSpeed(vid, -1)

    elsobbseget_ado_autok = currently_yielding


def _get_target_lane_projection(target_x, target_y, state):
    """Megkeresi a cél-sáv legközelebbi pontját és irányát a sima visszavezetéshez."""
    orig_route = state.get('orig_route', [])
    start_idx = max(0, state.get('orig_route_idx', 0))
    orig_lane_idx = max(0, state.get('orig_lane_idx', 0))

    if not orig_route or start_idx >= len(orig_route):
        return None

    best_idx = start_idx
    best_dist = float('inf')
    best_proj = (target_x, target_y)
    best_angle = None

    for idx in range(start_idx, len(orig_route)):
        edge_id = orig_route[idx]
        num_lanes = traci.edge.getLaneNumber(edge_id)
        t_lane_idx = min(orig_lane_idx, max(0, num_lanes - 1))
        lane_id = f"{edge_id}_{t_lane_idx}"
        try:
            shape = traci.lane.getShape(lane_id)
            for i in range(len(shape) - 1):
                x1, y1 = shape[i]
                x2, y2 = shape[i + 1]
                dx, dy = x2 - x1, y2 - y1
                seg_len_sq = dx * dx + dy * dy
                if seg_len_sq == 0:
                    continue
                t = max(0.0, min(1.0, ((target_x - x1) * dx + (target_y - y1) * dy) / seg_len_sq))
                px = x1 + t * dx
                py = y1 + t * dy
                d = math.hypot(target_x - px, target_y - py)
                if d < best_dist:
                    best_dist = d
                    best_idx = idx
                    best_proj = (px, py)
                    best_angle = math.degrees(math.atan2(dx, dy)) % 360.0
        except Exception:
            continue

    return orig_route[best_idx], best_idx, best_proj, best_angle


def _restore_vehicle_route(veh_id, target_x, target_y, sp_angle, state):
    """
    Visszailleszti az autót a saját irányú sávjába hosszirányú visszaugrás nélkül,
    és visszaállítja az eredeti útvonalát (route).
    """
    orig_route = state.get('orig_route', [])
    orig_lane_idx = max(0, state.get('orig_lane_idx', 0))
    proj_info = _get_target_lane_projection(target_x, target_y, state)
    if not proj_info:
        return

    matched_edge, best_idx, _, lane_angle = proj_info
    num_lanes = traci.edge.getLaneNumber(matched_edge)
    target_lane_idx = min(orig_lane_idx, max(0, num_lanes - 1))
    final_angle = lane_angle if lane_angle is not None else sp_angle

    # A jármű aktuális (target_x, target_y) pozícióját használjuk, hogy ne ugorjon hátra
    traci.vehicle.moveToXY(
        vehID=veh_id,
        edgeID=matched_edge,
        lane=target_lane_idx,
        x=target_x,
        y=target_y,
        angle=final_angle,
        keepRoute=1
    )

    remaining_route = orig_route[best_idx:]
    if remaining_route:
        try:
            traci.vehicle.setRoute(veh_id, remaining_route)
        except Exception as e:
            print(f"⚠️ Útvonal-visszaállítási figyelmeztetés ({veh_id}): {e}")


def check_and_avoid_with_spline(potholes, splines=None):
    """
    Kétirányú elsőbbségadással kezeli a kátyúkerülést:
    - Ha már meg van kezdve a kikerülés, a szembejövő megáll és megvárja.
    - Ha még nincs megkezdve, de jönnek szemből, a kikerülő megáll a kátyú előtt.
    - A manőver végén visszaállítja a jármű eredeti sávját és útvonalát.
    """
    vehicles = traci.vehicle.getIDList()
    dt = traci.simulation.getDeltaT()

    for vid in list(elkerulo_autok.keys()):
        if vid not in vehicles:
            del elkerulo_autok[vid]
    for vid in list(elkerult_katyuk.keys()):
        if vid not in vehicles:
            del elkerult_katyuk[vid]
    for vid in list(varakozo_autok.keys()):
        if vid not in vehicles:
            del varakozo_autok[vid]

    # 1. Már megkezdett kikerülési ívek védelme a szembejövőkkel szemben
    _yield_to_active_avoidance(vehicles)

    for veh_id in vehicles:
        veh_x, veh_y = traci.vehicle.getPosition(veh_id)
        veh_angle = traci.vehicle.getAngle(veh_id)
        veh_speed = traci.vehicle.getSpeed(veh_id)

        # --- A) FOLYAMATBAN LÉVŐ KIKERÜLÉS ---
        if veh_id in elkerulo_autok:
            state = elkerulo_autok[veh_id]
            sp = state['spline']
            total_len = sp['cum_dist'][-1]

            state['current_s'] += state['speed'] * dt
            sp_x, sp_y, sp_angle = _interpolate_spline(sp, state['current_s'])

            # 1. Belépési átmeneti simítás (első 4.0 m)
            traveled = state['current_s'] - state['start_s_init']
            entry_blend = min(1.0, max(0.0, traveled / 4.0))
            if entry_blend < 1.0:
                linear_x = state['start_x'] + traveled * math.sin(math.radians(state['start_angle']))
                linear_y = state['start_y'] + traveled * math.cos(math.radians(state['start_angle']))
                target_x = (1.0 - entry_blend) * linear_x + entry_blend * sp_x
                target_y = (1.0 - entry_blend) * linear_y + entry_blend * sp_y
            else:
                target_x, target_y = sp_x, sp_y

            # 2. Kilépési átmeneti simítás (utolsó 4.0 m visszavezetése a cél-sáv középvonalára)
            remaining_s = total_len - state['current_s']
            if 0.0 < remaining_s < 4.0:
                proj_info = _get_target_lane_projection(target_x, target_y, state)
                if proj_info:
                    _, _, (proj_x, proj_y), lane_angle = proj_info
                    exit_blend = 1.0 - (remaining_s / 4.0)
                    target_x = (1.0 - exit_blend) * target_x + exit_blend * proj_x
                    target_y = (1.0 - exit_blend) * target_y + exit_blend * proj_y
                    if lane_angle is not None:
                        diff = (lane_angle - sp_angle + 180.0) % 360.0 - 180.0
                        sp_angle = (sp_angle + exit_blend * diff) % 360.0

            if state['current_s'] >= total_len:
                _restore_vehicle_route(veh_id, target_x, target_y, sp_angle, state)
                print(f"✅ {veh_id} befejezte a kikerülést ({sp['id']}) és visszakapta az eredeti útvonalát.")
                del elkerulo_autok[veh_id]
                # Átmeneti lépésen tartja az aktuális sebességet, majd a SUMO átveszi a gyorsítást
                traci.vehicle.slowDown(veh_id, state['speed'], 0.2)
            else:
                traci.vehicle.moveToXY(
                    vehID=veh_id,
                    edgeID="",
                    lane=-1,
                    x=target_x,
                    y=target_y,
                    angle=sp_angle,
                    keepRoute=2
                )
                traci.vehicle.setSpeed(veh_id, state['speed'])
            continue

        # Ha a jármű éppen egy már kikerülést végző szembejövőnek ad elsőbbséget, ne indítson saját ívet
        if veh_id in elsobbseget_ado_autok:
            continue

        # --- B) ÚJ KÁTYÚ ÉSZLELÉSE ÉS SZEMBESÁV ELLENŐRZÉSE ---
        veh_lane = traci.vehicle.getLaneID(veh_id)
        decel = traci.vehicle.getDecel(veh_id)
        braking_dist = (veh_speed ** 2) / (2.0 * decel) if decel > 0 else 0.0
        done_set = elkerult_katyuk.setdefault(veh_id, set())
        handled_pothole = False

        for p in potholes:
            if p['id'] in done_set:
                continue

            dist = math.hypot(veh_x - p['x'], veh_y - p['y'])

            if veh_lane == p.get('lane_id') or (veh_lane.startswith(":") and dist <= 25.0):
                fx, fy = p['forward_vec']
                forward_dist = (p['x'] - veh_x) * fx + (p['y'] - veh_y) * fy
                if forward_dist <= 0:
                    continue

                handled_pothole = True
                assigned = p.get('assigned_splines', [])
                if assigned:
                    chosen_sp, start_s = _pick_variant_for_pothole(veh_x, veh_y, p)
                    if chosen_sp:
                        maneuver_speed = max(min(veh_speed, 8.0), 5.5)

                        # Megnézzük, jönnek-e szemből a manőver időtartama alatt
                        if _has_oncoming_traffic(veh_id, chosen_sp, start_s, maneuver_speed, p, vehicles):
                            stop_margin = max(p.get('stop_dist', 6.0), p.get('radius', 0.5) + 3.5)
                            if veh_id not in varakozo_autok:
                                print(f"⏳ {veh_id} megáll és megvárja a szembejövő forgalmat ('{p['id']}').")
                            varakozo_autok[veh_id] = p['id']

                            if forward_dist <= stop_margin + 0.8:
                                traci.vehicle.setSpeed(veh_id, 0.0)
                            elif forward_dist <= stop_margin + braking_dist + 4.0:
                                safe_decel = max(decel * 0.85, 2.5)
                                target_v = math.sqrt(max(0.0, 2.0 * safe_decel * (forward_dist - stop_margin)))
                                traci.vehicle.setSpeed(veh_id, target_v)
                            elif veh_speed > 7.0:
                                traci.vehicle.setSpeed(veh_id, 7.0)
                            break

                        # Szabad a szembesáv -> kikerülés indítása
                        if veh_id in varakozo_autok:
                            del varakozo_autok[veh_id]

                        print(
                            f"🚗 {veh_id} kikerüli '{p['id']}' kátyút "
                            f"('{chosen_sp['id']}' ívvel, referencia: {p.get('matched_ref')})."
                        )
                        done_set.add(p['id'])
                        elkerulo_autok[veh_id] = {
                            'spline': chosen_sp,
                            'current_s': start_s,
                            'start_s_init': start_s,
                            'start_x': veh_x,
                            'start_y': veh_y,
                            'start_angle': veh_angle,
                            'speed': maneuver_speed,
                            'orig_route': list(traci.vehicle.getRoute(veh_id)),
                            'orig_route_idx': traci.vehicle.getRouteIndex(veh_id),
                            'orig_lane_idx': traci.vehicle.getLaneIndex(veh_id)
                        }
                    else:
                        if dist <= (p.get('stop_dist', 10.0) + braking_dist + 10.0) and veh_speed > 7.0:
                            traci.vehicle.setSpeed(veh_id, 7.0)
                    break
                else:
                    if dist <= (p.get('stop_dist', 10.0) + braking_dist):
                        traci.vehicle.setSpeed(veh_id, 0.0)
                    break

        # Ha korábban várakozott, de már nincs előtte kezeletlen kátyú, adjuk vissza a sebességet
        if not handled_pothole and veh_id in varakozo_autok:
            del varakozo_autok[veh_id]
            traci.vehicle.setSpeed(veh_id, -1)