#!/usr/bin/env python3
"""IFC, DXF and normalized BIM JSON takeoff adapter.

IFC parsing uses IfcOpenShell; DXF parsing uses ezdxf. RVT/PLN/DWG are intentionally
not parsed natively. Those formats must first be exported by their authoring tools.
"""
import argparse
import fnmatch
import json
import math
import os
import sys
from collections import defaultdict
from pathlib import Path


def emit_error(message):
    print(json.dumps({"error": message}))
    raise SystemExit(2)


def clean_name(value):
    return str(value or "").strip().lower().replace("_", " ").replace("-", " ")


def value_from(mapping, names, default=None):
    wanted = {clean_name(name) for name in names}
    for key, value in (mapping or {}).items():
        if clean_name(key) in wanted and value is not None:
            if isinstance(value, dict) and "value" in value:
                return value["value"]
            return value
    return default


def values_from(mapping, names):
    wanted = {clean_name(name) for name in names}
    values = []
    for key, value in (mapping or {}).items():
        if clean_name(key) in wanted and value is not None:
            if isinstance(value, dict) and "value" in value:
                value = value["value"]
            values.append(value)
    return values


def safe_float(value, default=0.0):
    try:
        result = float(value)
        return result if math.isfinite(result) else default
    except (TypeError, ValueError):
        return default


def optional_float(value):
    if value is None or value == "":
        return None
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def valid_thickness(value):
    value = safe_float(value, float("nan"))
    return math.isfinite(value) and 0.05 <= value <= 1.0


def valid_height(value):
    value = safe_float(value, float("nan"))
    return math.isfinite(value) and 0.5 <= value <= 15.0


def sum_material_layers(layer_thicknesses, scale=1.0):
    total = sum(max(0.0, safe_float(value)) * scale for value in layer_thicknesses)
    return (total, "material_layers") if valid_thickness(total) else (0.0, None)


def first_valid_thickness(candidates):
    for value, source in candidates:
        value = safe_float(value, float("nan"))
        if valid_thickness(value):
            return value, source
    return None


def resolve_thickness(candidates, allow_assumed=False, default=None):
    found = first_valid_thickness(candidates)
    if found:
        return found
    default = optional_float(default)
    if allow_assumed and default is not None and valid_thickness(default):
        return default, "assumed"
    return None, "not_found"


def resolve_height(candidates, allow_assumed=False, default=None):
    for value, source in candidates:
        value = optional_float(value)
        if value is not None and valid_height(value):
            return value, source
    default = optional_float(default)
    if allow_assumed and default is not None and valid_height(default):
        return default, "assumed"
    return None, "not_found"


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def centerline_pair_relation(first, second):
    if (first.get("levelName") or "Unassigned level") != (second.get("levelName") or "Unassigned level"):
        return None
    if first.get("wallRef") and first.get("wallRef") == second.get("wallRef"):
        return None
    first_points = first.get("centerlinePoints") or []
    second_points = second.get("centerlinePoints") or []
    if len(first_points) < 2 or len(second_points) < 2:
        return None
    a, b = first_points[0], first_points[-1]
    c, d = second_points[0], second_points[-1]
    first_dx, first_dy = b[0] - a[0], b[1] - a[1]
    second_dx, second_dy = d[0] - c[0], d[1] - c[1]
    first_length, second_length = math.hypot(first_dx, first_dy), math.hypot(second_dx, second_dy)
    if not first_length or not second_length:
        return None
    ux, uy = first_dx / first_length, first_dy / first_length
    vx, vy = second_dx / second_length, second_dy / second_length
    if abs(ux * vx + uy * vy) < math.cos(math.radians(2)):
        return None
    offsets = [
        abs((point[0] - a[0]) * uy - (point[1] - a[1]) * ux)
        for point in (c, d)
    ]
    offset = max(offsets)
    projections = [(point[0] - a[0]) * ux + (point[1] - a[1]) * uy for point in (c, d)]
    overlap = max(0.0, min(first_length, max(projections)) - max(0.0, min(projections)))
    overlap_ratio = overlap / min(first_length, second_length)
    thickness = min(safe_float(first.get("thickness")), safe_float(second.get("thickness")))
    if thickness > 0 and offset < thickness and overlap_ratio > 0.8:
        return "duplicate"
    endpoints_gap = min(distance(p, q) for p in (a, b) for q in (c, d))
    compatible = (
        first.get("wallType") == second.get("wallType")
        and abs(safe_float(first.get("thickness")) - safe_float(second.get("thickness"))) <= 0.001
        and abs(safe_float(first.get("height")) - safe_float(second.get("height"))) <= 0.01
    )
    if compatible and overlap < 0.01 and endpoints_gap <= 0.05 and offset <= 0.05:
        return "merge"
    return None


def wall_pair_candidates(walls):
    candidates = []
    for first_index, first in enumerate(walls):
        for second in walls[first_index + 1:]:
            kind = centerline_pair_relation(first, second)
            if kind:
                candidates.append((first, second, kind))
    return candidates


def segment_intersection(a, b, c, d, tolerance=1e-8):
    ax, ay = a; bx, by = b; cx, cy = c; dx, dy = d
    den = (ax - bx) * (cy - dy) - (ay - by) * (cx - dx)
    if abs(den) <= tolerance:
        return None
    det1 = ax * by - ay * bx; det2 = cx * dy - cy * dx
    x = (det1 * (cx - dx) - (ax - bx) * det2) / den
    y = (det1 * (cy - dy) - (ay - by) * det2) / den
    eps = 1e-7
    if min(ax, bx) - eps <= x <= max(ax, bx) + eps and min(ay, by) - eps <= y <= max(ay, by) + eps and min(cx, dx) - eps <= x <= max(cx, dx) + eps and min(cy, dy) - eps <= y <= max(cy, dy) + eps:
        return (x, y)
    return None


def point_segment_distance(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    denom = dx * dx + dy * dy
    t = 0 if denom == 0 else max(0, min(1, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / denom))
    nearest = (a[0] + t * dx, a[1] + t * dy)
    return distance(point, nearest), t


def principal_axis(walls):
    xx = yy = xy = 0.0
    for wall in walls:
        points = wall.get("centerlinePoints") or []
        if len(points) < 2:
            continue
        for a, b in zip(points, points[1:]):
            length = distance(a, b)
            if not length:
                continue
            ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
            xx += length * ux * ux; yy += length * uy * uy; xy += length * ux * uy
    angle = 0.5 * math.atan2(2 * xy, xx - yy)
    return (math.cos(angle), math.sin(angle))


def junction_data(walls, tolerance=0.01, ifc_relations=None):
    settings_tolerance = max(0.0, safe_float(tolerance, 0.05))
    relations = ifc_relations or {}
    by_key = {wall["_key"]: wall for wall in walls}
    candidates = []
    relation_resolved = set()

    def wall_tolerance(wall):
        return max(settings_tolerance, 0.5 * max(0.0, safe_float(wall.get("thickness"))) + settings_tolerance)

    def extended(points, thickness):
        if len(points) < 2:
            return points
        half = max(0.0, safe_float(thickness)) / 2
        first_dx, first_dy = points[1][0] - points[0][0], points[1][1] - points[0][1]
        first_len = math.hypot(first_dx, first_dy) or 1
        last_dx, last_dy = points[-1][0] - points[-2][0], points[-1][1] - points[-2][1]
        last_len = math.hypot(last_dx, last_dy) or 1
        return [(points[0][0] - first_dx / first_len * half, points[0][1] - first_dy / first_len * half)] + points + [
            (points[-1][0] + last_dx / last_len * half, points[-1][1] + last_dy / last_len * half)
        ]

    def add(point, incidents, relation=False, candidate_distance=0.0, candidate_tolerance=None):
        if len(incidents) < 2:
            return
        candidates.append({
            "point": point,
            "incidents": incidents,
            "relation": relation,
            "distance": max(0.0, safe_float(candidate_distance)),
            "tolerance": max(0.0, safe_float(candidate_tolerance, settings_tolerance)),
        })

    storeys = defaultdict(list)
    for wall in walls:
        wall["qaFlags"] = wall.setdefault("qaFlags", [])
        wall["junctionCountsByType"] = defaultdict(int)
        wall["_junctionSources"] = set()
        storeys[wall.get("levelName") or "Unassigned level"].append(wall)
        if len(wall.get("centerlinePoints") or []) < 2:
            wall["junctionResolved"] = False

    for level_walls in storeys.values():
        extended_points = {wall["_key"]: extended(wall["centerlinePoints"], wall.get("thickness")) for wall in level_walls}
        relation_pairs = set()
        for pair, relation_types in relations.items():
            if len(pair) != 2 or pair[0] not in by_key or pair[1] not in by_key:
                continue
            first, second = by_key[pair[0]], by_key[pair[1]]
            if first not in level_walls or second not in level_walls:
                continue
            rel_by_wall = relation_types if isinstance(relation_types, dict) else {}
            rel = {key: {str(item).upper().replace("'", "").replace('"', "").split(".")[-1] for item in values}
                   for key, values in rel_by_wall.items()}
            if not rel:
                flat = {str(item).upper().replace("'", "").replace('"', "").split(".")[-1] for item in relation_types}
                rel = {pair[0]: flat, pair[1]: flat}
            if not any(values.intersection({"ATSTART", "ATEND", "ATPATH"}) for values in rel.values()):
                continue
            relation_pairs.add(tuple(sorted(pair)))
            points_one, points_two = first["centerlinePoints"], second["centerlinePoints"]
            relation_resolved.update(pair)
            first_types = rel.get(pair[0], set())
            second_types = rel.get(pair[1], set())
            path_count = int("ATPATH" in first_types) + int("ATPATH" in second_types)
            if path_count == 2:
                hit = next((segment_intersection(a, b, c, d) for a, b in zip(points_one, points_one[1:])
                            for c, d in zip(points_two, points_two[1:]) if segment_intersection(a, b, c, d)), None)
                point = hit or (points_one[-1] if points_one else points_two[-1] if points_two else (0, 0))
                roles = {first["_key"]: "mid", second["_key"]: "mid"}
            else:
                endpoint_wall = first if "ATPATH" in second_types else second if "ATPATH" in first_types else first
                other_wall = second if endpoint_wall is first else first
                endpoint_types = rel.get(endpoint_wall["_key"], set())
                end = endpoint_wall["centerlinePoints"][0 if "ATSTART" in endpoint_types else -1] if endpoint_wall["centerlinePoints"] else (0, 0)
                if len(other_wall["centerlinePoints"]) > 1:
                    nearest = min(
                        (point_segment_distance(end, a, b)[0], (a, b), point_segment_distance(end, a, b)[1])
                        for a, b in zip(other_wall["centerlinePoints"], other_wall["centerlinePoints"][1:])
                    )
                    projection = (nearest[1][0][0] + (nearest[1][1][0] - nearest[1][0][0]) * nearest[2],
                                  nearest[1][0][1] + (nearest[1][1][1] - nearest[1][0][1]) * nearest[2])
                    point = ((end[0] + projection[0]) / 2, (end[1] + projection[1]) / 2)
                else:
                    point = end
                roles = {endpoint_wall["_key"]: "end", other_wall["_key"]: "mid" if "ATPATH" in rel.get(other_wall["_key"], set()) else "end"}
            add(point, roles, True, candidate_tolerance=max(wall_tolerance(first), wall_tolerance(second)))
            first_direction, second_direction = first.get("direction", (0, 0)), second.get("direction", (0, 0))
            collinear = abs(first_direction[0] * second_direction[0] + first_direction[1] * second_direction[1]) > 0.985
            candidates[-1]["relationKind"] = "Cross-Junction" if path_count == 2 else "T-Junction" if path_count == 1 else "None / Straight" if collinear else "L-Junction"

        for index, one in enumerate(level_walls):
            points_one = one.get("centerlinePoints") or []
            if len(points_one) < 2:
                continue
            for two in level_walls[index + 1:]:
                points_two = two.get("centerlinePoints") or []
                if len(points_two) < 2:
                    continue
                pair = tuple(sorted((one["_key"], two["_key"])))
                if pair in relation_pairs:
                    continue
                threshold = max(wall_tolerance(one), wall_tolerance(two))
                extended_one, extended_two = extended_points[one["_key"]], extended_points[two["_key"]]

                for first_index, first_end in enumerate((points_one[0], points_one[-1])):
                    for second_index, second_end in enumerate((points_two[0], points_two[-1])):
                        direct = distance(first_end, second_end)
                        extended_ends = distance(extended_one[0 if first_index == 0 else -1], extended_two[0 if second_index == 0 else -1])
                        if direct <= threshold or extended_ends <= threshold:
                            add(((first_end[0] + second_end[0]) / 2, (first_end[1] + second_end[1]) / 2),
                                {one["_key"]: "end", two["_key"]: "end"}, candidate_distance=min(direct, extended_ends), candidate_tolerance=threshold)

                for endpoint_index, endpoint in enumerate((points_one[0], points_one[-1])):
                    tested_endpoint = extended_one[0 if endpoint_index == 0 else -1]
                    for a, b in zip(points_two, points_two[1:]):
                        dist, projection = point_segment_distance(tested_endpoint, a, b)
                        if dist <= threshold and 0.05 < projection < 0.95:
                            add(tested_endpoint, {one["_key"]: "end", two["_key"]: "mid"}, candidate_distance=dist, candidate_tolerance=threshold)
                for endpoint_index, endpoint in enumerate((points_two[0], points_two[-1])):
                    tested_endpoint = extended_two[0 if endpoint_index == 0 else -1]
                    for a, b in zip(points_one, points_one[1:]):
                        dist, projection = point_segment_distance(tested_endpoint, a, b)
                        if dist <= threshold and 0.05 < projection < 0.95:
                            add(tested_endpoint, {one["_key"]: "mid", two["_key"]: "end"}, candidate_distance=dist, candidate_tolerance=threshold)

                for a, b in zip(points_one, points_one[1:]):
                    for c, d in zip(points_two, points_two[1:]):
                        hit = segment_intersection(a, b, c, d)
                        _, first_position = point_segment_distance(hit, a, b) if hit else (0, 0)
                        _, second_position = point_segment_distance(hit, c, d) if hit else (0, 0)
                        if hit and 0.05 < first_position < 0.95 and 0.05 < second_position < 0.95:
                            add(hit, {one["_key"]: "mid", two["_key"]: "mid"}, candidate_distance=0, candidate_tolerance=threshold)

    clustered = []
    for candidate in candidates:
        threshold = max((wall_tolerance(by_key[key]) for key in candidate["incidents"]), default=settings_tolerance)
        cluster = next((item for item in clustered if distance(candidate["point"], item["point"]) <= threshold), None)
        if cluster is None:
            clustered.append({
                "point": candidate["point"],
                "incidents": dict(candidate["incidents"]),
                "relation": candidate["relation"],
                "distance": candidate["distance"],
                "tolerance": max(threshold, candidate["tolerance"]),
            })
        else:
            for key, role in candidate["incidents"].items():
                if key not in cluster["incidents"] or role == "end":
                    cluster["incidents"][key] = role
            cluster["relation"] = cluster["relation"] or candidate["relation"]
            cluster["distance"] = min(cluster["distance"], candidate["distance"])
            cluster["tolerance"] = max(cluster["tolerance"], threshold, candidate["tolerance"])

    def parallel(one, two):
        first = one.get("direction", (0, 0))
        second = two.get("direction", (0, 0))
        return abs(first[0] * second[0] + first[1] * second[1]) > 0.985

    for cluster in clustered:
        incident = sorted(cluster["incidents"])
        if len(incident) < 2:
            continue
        if cluster["relation"]:
            related_candidates = [candidate for candidate in candidates if candidate.get("relation")
                                  and set(candidate["incidents"]).issubset(set(incident))
                                  and distance(candidate["point"], cluster["point"]) <= max(wall_tolerance(by_key[key]) for key in incident)]
            kind = next((candidate.get("relationKind") for candidate in related_candidates if candidate.get("relationKind")), None)
        else:
            kind = None
        if kind is None and len(incident) == 2:
            first, second = (by_key[key] for key in incident)
            roles = [cluster["incidents"][key] for key in incident]
            if roles.count("end") == 1:
                kind = "T-Junction"
            elif roles.count("end") == 2:
                kind = "None / Straight" if parallel(first, second) else "L-Junction"
            else:
                kind = "Cross-Junction"
        elif kind is None:
            kind = "Cross-Junction" if len(incident) == 4 else "T-Junction" if len(incident) == 3 else "Other"
        end_owners = [key for key in incident if cluster["incidents"].get(key) == "end"]
        owner = sorted(end_owners or incident)[0]
        by_key[owner]["junctionCountsByType"][kind] += 1
        by_key[owner]["_junctionSources"].add("model relations" if cluster["relation"] else "geometry")
        cluster["kind"] = kind
        cluster["owner"] = owner

    nodes = []
    for cluster in clustered:
        if len(cluster["incidents"]) >= 2:
            nodes.append({
                "point": cluster["point"],
                "walls": sorted(cluster["incidents"]),
                "type": cluster.get("kind", "Other"),
                "owner": cluster.get("owner"),
                "source": "model relations" if cluster["relation"] else "geometry",
                "distance": cluster["distance"],
                "tolerance": cluster["tolerance"],
            })
    for wall in walls:
        if wall.get("junctionManual"):
            continue
        kinds = wall["junctionCountsByType"]
        wall["junctionSource"] = (
            next(iter(wall["_junctionSources"])) if len(wall["_junctionSources"]) == 1
            else "Mixed sources" if wall["_junctionSources"]
            else "geometry" if len(wall.get("centerlinePoints") or []) >= 2
            else "Not found in file"
        )
        wall["junctionBreakdown"] = [{"type": kind, "count": count} for kind, count in sorted(kinds.items())]
        wall["junctionCount"] = sum(kinds.values())
        wall["junctionType"] = max(kinds, key=kinds.get) if len(kinds) == 1 else "Mixed junctions" if kinds else "None / Straight"
        wall["junctionResolved"] = bool(len(wall.get("centerlinePoints") or []) >= 2 or wall["_key"] in relation_resolved)
        if not wall["junctionResolved"]:
            wall["junctionType"] = "Other"
            if "Unresolved junction" not in wall["qaFlags"]:
                wall["qaFlags"].append("Unresolved junction")
    return nodes


def group_walls(walls, project_id, source_file, batch_id, options, low_confidence=False):
    if not walls:
        return []
    axis = principal_axis(walls)
    review_wall_keys = {
        wall["_key"]
        for pair in wall_pair_candidates(walls)
        for wall in pair[:2]
    }
    classification = options.get("classification", "major-axis")
    threshold = safe_float(options.get("lengthThreshold"), 4.0)
    axis_rule = "major-axis"
    if classification == "length-threshold":
        axis_rule = "length-threshold"
    grouped = {}
    for wall in walls:
        length = optional_float(wall.get("length"))
        height = optional_float(wall.get("height"))
        thickness = optional_float(wall.get("thickness"))
        openings = optional_float(wall.get("openingsArea"))
        if length is None:
            wall_class = "UNCLASSIFIED"
        elif classification == "length-threshold":
            wall_class = "LONG" if length >= threshold else "SHORT"
        else:
            direction = wall.get("direction", (0, 0))
            wall_class = "LONG" if abs(direction[0] * axis[0] + direction[1] * axis[1]) >= abs(direction[0] * axis[1] - direction[1] * axis[0]) else "SHORT"
        kind = wall.get("junctionType", "Other")
        profile = tuple(sorted((str(item["type"]), int(item["count"])) for item in (wall.get("junctionBreakdown") or []) if int(item["count"]) > 0))
        if not profile and safe_float(wall.get("junctionCount")) > 0:
            profile = ((kind, int(safe_float(wall.get("junctionCount")))),)
        level = wall.get("levelName") or "Unassigned level"
        zone = wall.get("zone") or "Unassigned zone"
        identity = wall["_key"] if wall["_key"] in review_wall_keys else None
        key = (level, zone, round(length, 3) if length is not None else None, round(height, 3) if height is not None else None, round(thickness, 3) if thickness is not None else None, wall.get("thicknessSource", ""), wall.get("heightSource", ""), wall.get("wallType", ""), safe_float(wall.get("manualCorrection")), profile, kind, bool(wall.get("junctionManual")), wall_class, wall.get("measurementBasis", "Centre-to-centre"), identity)
        if key not in grouped:
            grouped[key] = {
                "projectId": project_id,
                "wallRef": wall.get("wallRef") or wall.get("_key"),
                "wallName": wall.get("wallName", ""),
                "wallType": wall.get("wallType", ""),
                "shortGuid": wall.get("shortGuid", ""),
                "wallLocation": f"{level} · {zone}",
                "levelName": level,
                "zone": zone,
                "length": length,
                "lengthSource": wall.get("lengthSource", ""),
                "height": height,
                "heightSource": wall.get("heightSource", ""),
                "thickness": thickness,
                "thicknessSource": wall.get("thicknessSource", ""),
                "wallCount": 0,
                "openingsArea": 0.0,
                "openingsComplete": True,
                "openingsAreaSource": "geometry",
                "openingRefs": [],
                "openingDetails": [],
                "measurementBasis": wall.get("measurementBasis", "Centre-to-centre"),
                "junctionType": kind,
                "junctionCount": 0,
                "junctionSource": wall.get("junctionSource", "Not found in file"),
                "junctionBreakdown": defaultdict(int),
                "junctionResolved": True,
                "junctionManual": bool(wall.get("junctionManual")),
                "junctionGeometry": [],
                "manualCorrection": safe_float(wall.get("manualCorrection")),
                "wallClass": wall_class,
                "sourceFile": source_file,
                "importBatchId": batch_id,
                "confidence": "LOW" if low_confidence else wall.get("confidence", "HIGH"),
                "qaFlags": [],
                "duplicateDecisions": [],
            }
        row = grouped[key]
        row["wallCount"] += 1
        if openings is None or wall.get("openingsComplete") is False:
            row["openingsComplete"] = False
        else:
            row["openingsArea"] += openings
        row["openingRefs"].extend(wall.get("openingRefs") or [])
        row["openingDetails"].extend(wall.get("openingDetails") or [])
        if wall.get("openingsAreaSource") != "geometry":
            row["openingsAreaSource"] = wall.get("openingsAreaSource") or "Not found in file"
        breakdown = wall.get("junctionBreakdown") or ([{"type": kind, "count": safe_float(wall.get("junctionCount"))}] if safe_float(wall.get("junctionCount")) > 0 else [])
        for item in breakdown:
            row["junctionBreakdown"][item["type"]] += int(safe_float(item.get("count")))
        row["junctionCount"] += int(safe_float(wall.get("junctionCount")))
        if row["junctionSource"] != wall.get("junctionSource"):
            row["junctionSource"] = "Mixed sources"
        row["junctionResolved"] = row["junctionResolved"] and wall.get("junctionResolved", kind != "Other")
        row["junctionManual"] = row["junctionManual"] or bool(wall.get("junctionManual"))
        row["junctionGeometry"].append({
            "id": wall.get("_key"),
            "wallRef": wall.get("wallRef") or wall.get("_key"),
            "centerlinePoints": wall.get("centerlinePoints") or [],
            "direction": wall.get("direction", (0, 0)),
            "levelName": level,
            "zone": zone,
            "wallType": wall.get("wallType", ""),
            "thickness": thickness,
            "height": height,
            "junctionManual": bool(wall.get("junctionManual")),
            "junctionType": wall.get("junctionType"),
            "junctionCount": safe_float(wall.get("junctionCount")),
            "openingsArea": openings,
            "openingsComplete": wall.get("openingsComplete", openings is not None),
            "openingsAreaSource": wall.get("openingsAreaSource", ""),
            "openingRefs": wall.get("openingRefs") or [],
            "openingDetails": wall.get("openingDetails") or [],
        })
        if wall.get("qaFlags"):
            row["qaFlags"].extend(wall["qaFlags"])
        row["duplicateDecisions"].extend(wall.get("duplicateDecisions") or [])
        ref = wall.get("wallRef") or wall.get("_key")
        if ref and ref not in row["wallRef"].split(", "):
            row["wallRef"] += f", {ref}"
        # Collect wall names and GUIDs for grouped rows
        if wall.get("wallName") and wall.get("wallName") not in (row.get("wallNames") or ""):
            row["wallNames"] = (row.get("wallNames") or "") + (", " if row.get("wallNames") else "") + wall.get("wallName")
        if wall.get("shortGuid") and wall.get("shortGuid") not in (row.get("shortGuids") or ""):
            row["shortGuids"] = (row.get("shortGuids") or "") + (", " if row.get("shortGuids") else "") + wall.get("shortGuid")
    for row in grouped.values():
        if not row["openingsComplete"]:
            row["openingsArea"] = None
        row["qaFlags"] = sorted(set(row["qaFlags"]))
        row["duplicateDecisions"] = sorted(set(row["duplicateDecisions"]))
        row["openingRefs"] = sorted(set(row["openingRefs"]))
        row["junctionBreakdown"] = [{"type": kind, "count": count} for kind, count in sorted(row["junctionBreakdown"].items())]
        # No longer block on zero values - QA flags are informational only
        if row["thicknessSource"] == "assumed" and "Thickness assumed" not in " ".join(row["qaFlags"]):
            row["qaFlags"].append(f"Thickness assumed {row['thickness']:.3f}m")
        if row["heightSource"] == "assumed" and "Height assumed" not in " ".join(row["qaFlags"]):
            row["qaFlags"].append(f"Height assumed {row['height']:.3f}m")
        if row["openingsArea"] is not None and row["length"] is not None and row["height"] is not None and row["openingsArea"] > row["length"] * row["height"] * row["wallCount"]: row["qaFlags"].append("Openings exceed gross area")
        if not row["junctionResolved"] or row["junctionType"] == "Other":
            if "Unresolved junction" not in row["qaFlags"]: row["qaFlags"].append("Unresolved junction")
        if row["junctionManual"] and "MANUAL" not in row["qaFlags"]: row["qaFlags"].append("MANUAL")
    return list(grouped.values())


def opening_dimensions(vertices, wall):
    if len(vertices) < 3 or len(wall.get("centerlinePoints") or []) < 2:
        return None
    points = wall["centerlinePoints"]
    dx, dy = points[-1][0] - points[0][0], points[-1][1] - points[0][1]
    length = math.hypot(dx, dy)
    if length <= 0:
        return None
    ux, uy = dx / length, dy / length
    width_values = [point[0] * ux + point[1] * uy for point in vertices]
    height_values = [point[2] for point in vertices]
    width = max(width_values) - min(width_values)
    height = max(height_values) - min(height_values)
    return {"width": width, "height": height, "area": width * height}


def choose_opening_dimensions(vertices, wall, scale):
    candidates = []
    for candidate in (vertices, [(x * scale, y * scale, z * scale) for x, y, z in vertices]):
        dimensions = opening_dimensions(candidate, wall)
        if not dimensions:
            continue
        wall_length = optional_float(wall.get("length"))
        wall_height = optional_float(wall.get("height"))
        width = dimensions["width"]
        height = dimensions["height"]
        if width >= 0.01 and height >= 0.1:
            if wall_length is not None and width > wall_length + 0.5:
                continue
            if wall_height is not None and height > wall_height + 0.5:
                continue
            candidates.append(dimensions)
    if not candidates:
        return None
    return max(candidates, key=lambda dimensions: dimensions["area"])


def nearest_opening_host(opening, walls):
    center = opening.get("center")
    if center is None:
        return None
    candidates = []
    for wall in walls:
        points = wall.get("centerlinePoints") or []
        if len(points) < 2 or wall.get("length") is None:
            continue
        thickness = optional_float(wall.get("thickness"))
        end_tolerance = (thickness or 0) + 0.1
        thickness_band = thickness / 2 + 0.05 if thickness is not None else 0.1
        for start, end in zip(points, points[1:]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            segment_length = math.hypot(dx, dy)
            if segment_length <= 0:
                continue
            relative_x, relative_y = center[0] - start[0], center[1] - start[1]
            along = (relative_x * dx + relative_y * dy) / segment_length
            across = abs(relative_x * dy - relative_y * dx) / segment_length
            if not -end_tolerance <= along <= segment_length + end_tolerance or across > thickness_band:
                continue
            end_distance = max(0.0, -along, along - segment_length)
            candidates.append((across + end_distance, wall))
    return min(candidates, key=lambda pair: pair[0])[1] if candidates else None


def normalized_json(path, project_id, source_file, batch_id, options, debug_out=None):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    except Exception as exc:
        emit_error(f"Could not read converted BIM JSON: {exc}")
    units = str(data.get("units", data.get("lengthUnit", "m"))).lower()
    factors = {"m": 1, "meter": 1, "meters": 1, "mm": .001, "millimeter": .001, "millimeters": .001, "ft": .3048, "feet": .3048, "in": .0254, "inch": .0254, "inches": .0254}
    factor = factors.get(units, factors.get(str(options.get("unitOverride", "")).lower()))
    if not factor: emit_error(f"Unsupported or unknown JSON length unit '{units}'. Set a valid unit override.")
    raw_walls = data.get("walls", [])
    if not isinstance(raw_walls, list):
        emit_error("Converted BIM JSON must contain a walls array.")
    allow_assumed = options.get("allowAssumedValues") is True
    default_thickness = optional_float(options.get("defaultThickness"))
    default_height = optional_float(options.get("defaultHeight"))
    opening_inventory_present = any(key in data for key in ("openings", "doors", "windows"))
    top_level_opening_count = sum(
        len(data.get(key, [])) if isinstance(data.get(key, []), list) else 0
        for key in ("openings", "doors", "windows")
    )
    walls = []
    wall_by_ref = {}
    for index, item in enumerate(raw_walls):
        if not isinstance(item, dict):
            continue
        flags = list(item.get("qaFlags", []))
        key = str(item.get("id", item.get("wallRef", index)))
        wall_ref = str(item.get("wallRef", item.get("id", f"Wall {index + 1}")))
        raw_points = item.get("centerlinePoints") or []
        centerline = [(safe_float(point[0]) * factor, safe_float(point[1]) * factor) for point in raw_points if len(point) >= 2]
        raw_vertices = item.get("geometryVertices") or item.get("vertices") or []
        vertices = [
            (safe_float(point[0]) * factor, safe_float(point[1]) * factor, safe_float(point[2]) * factor)
            for point in raw_vertices if isinstance(point, (list, tuple)) and len(point) >= 3
        ]
        measured = mesh_wall_measurements(vertices, centerline) if vertices else None
        length = measured["length"] if measured else optional_float(item.get("length", item.get("centerlineLength")))
        if length is not None and not measured:
            length *= factor
        length_source = "geometry_mesh" if measured else "file_quantity" if length is not None else "not_found"
        thickness_candidate = measured["thickness"] if measured else optional_float(item.get("thickness"))
        if thickness_candidate is not None and not measured:
            thickness_candidate *= factor
        thickness, thickness_source = resolve_thickness(
            [(thickness_candidate, "geometry_mesh" if measured else item.get("thicknessSource") or "file")],
            allow_assumed,
            default_thickness,
        )
        height_candidate = measured["height"] if measured else optional_float(item.get("height"))
        if height_candidate is not None and not measured:
            height_candidate *= factor
        height, height_source = resolve_height(
            [(height_candidate, "geometry_mesh" if measured else item.get("heightSource") or "file")],
            allow_assumed,
            default_height,
        )
        if measured:
            centerline = measured["centerlinePoints"]
        direction = measured["direction"] if measured else (1, 0)
        if len(centerline) >= 2 and not measured:
            dx, dy = centerline[-1][0] - centerline[0][0], centerline[-1][1] - centerline[0][1]
            norm = math.hypot(dx, dy) or 1
            direction = (dx / norm, dy / norm)
        raw_openings = optional_float(item.get("openingsArea", item.get("openingArea")))
        if top_level_opening_count:
            openings = 0.0
        else:
            openings = raw_openings * factor * factor if raw_openings is not None else (0.0 if opening_inventory_present else None)
        openings_complete = openings is not None
        if thickness is None: flags.append("Missing thickness: Not found in file")
        if height is None: flags.append("Missing height: Not found in file")
        if not openings_complete: flags.append("Missing opening area: Not found in file")
        wall = {
            "_key": key,
            "wallRef": wall_ref,
            "wallName": item.get("wallName", ""),
            "wallType": item.get("wallType", ""),
            "length": length,
            "lengthSource": length_source,
            "height": height,
            "heightSource": height_source,
            "thickness": thickness,
            "thicknessSource": thickness_source,
            "openingsArea": openings,
            "openingsComplete": openings_complete,
            "openingsAreaSource": "file" if raw_openings is not None and not top_level_opening_count else "geometry" if opening_inventory_present else "Not found in file",
            "openingRefs": [],
            "openingDetails": [],
            "levelName": item.get("levelName", "Unassigned level"),
            "zone": item.get("zone", "Unassigned zone"),
            "measurementBasis": "Centre-to-centre",
            "junctionType": "Other",
            "junctionCount": 0,
            "junctionBreakdown": [],
            "junctionManual": False,
            "junctionResolved": False,
            "manualCorrection": safe_float(item.get("manualCorrection")) * factor,
            "direction": direction,
            "centerlinePoints": centerline,
            "qaFlags": flags,
            "confidence": item.get("confidence", "HIGH" if measured else "MEDIUM"),
        }
        walls.append(wall)
        wall_by_ref[key] = wall
        wall_by_ref[wall_ref] = wall
    raw_openings = []
    for kind in ("openings", "doors", "windows"):
        entries = data.get(kind, [])
        if isinstance(entries, list):
            raw_openings.extend((kind, entry) for entry in entries if isinstance(entry, dict))
    unassigned_openings = []
    opening_debug = []
    for opening_index, (opening_kind, item) in enumerate(raw_openings):
        opening_id = str(item.get("id", item.get("guid", f"{opening_kind}-{opening_index + 1}")))
        host_ref = str(item.get("hostWallId", item.get("hostWallRef", "")))
        relation_host = wall_by_ref.get(host_ref)
        vertices = item.get("geometryVertices") or item.get("vertices") or []
        normalized_vertices = [
            (safe_float(point[0]) * factor, safe_float(point[1]) * factor, safe_float(point[2]) * factor)
            for point in vertices if isinstance(point, (list, tuple)) and len(point) >= 3
        ]
        raw_center = item.get("center") or item.get("position")
        center = tuple(safe_float(value) * factor for value in raw_center[:3]) if isinstance(raw_center, (list, tuple)) and len(raw_center) >= 2 else None
        if center is None and normalized_vertices:
            center = tuple(sum(point[index] for point in normalized_vertices) / len(normalized_vertices) for index in range(3))
        geometry_host = nearest_opening_host({"center": center}, walls) if center is not None else None
        host = geometry_host or relation_host
        if host is None:
            unassigned_openings.append(opening_id)
            opening_debug.append({
                "id": opening_id,
                "type": opening_kind[:-1].title() if opening_kind.endswith("s") else opening_kind.title(),
                "host": None,
                "assigned": False,
                "source": "Not found in file",
                "widthM": None,
                "heightM": None,
                "areaM2": None,
                "reason": "Could not identify a host wall from geometry or model relations.",
            })
            continue
        if geometry_host is not None and relation_host is not None and geometry_host is not relation_host:
            host["qaFlags"].append("Opening host relation conflicts with geometry")
        dimensions = opening_dimensions(normalized_vertices, host) if normalized_vertices else None
        width = dimensions["width"] if dimensions else None
        height = dimensions["height"] if dimensions else None
        area = dimensions["area"] if dimensions else None
        if area is None:
            width_file, height_file = optional_float(item.get("width")), optional_float(item.get("height"))
            width = width_file * factor if width_file is not None else None
            height = height_file * factor if height_file is not None else None
            if width is not None and height is not None:
                area = width * height
            else:
                area = optional_float(item.get("area"))
                if area is not None:
                    area *= factor * factor
        if area is None:
            host["openingsComplete"] = False
            host["openingsAreaSource"] = "Not found in file"
            host["qaFlags"].append(f"{opening_kind[:-1].title()} dimensions not found in file")
        else:
            host["openingsArea"] = (host["openingsArea"] or 0) + area
            host["openingsAreaSource"] = "geometry" if dimensions else "file"
        host["openingsComplete"] = host["openingsComplete"] and area is not None
        detail = {
            "id": opening_id,
            "type": opening_kind[:-1].title() if opening_kind.endswith("s") else opening_kind.title(),
            "host": host["wallRef"],
            "storey": host["levelName"],
            "assigned": True,
            "source": "geometry" if dimensions else "file",
            "widthM": width,
            "heightM": height,
            "areaM2": area,
        }
        if area is None:
            detail["reason"] = "Opening width, height, or area could not be read from the file."
        host["openingRefs"].append(opening_id)
        host["openingDetails"].append(detail)
        opening_debug.append(detail)
        if not host["openingsComplete"]:
            host["openingsArea"] = None
    if unassigned_openings:
        for wall in walls:
            wall["openingsArea"] = None
            wall["openingsComplete"] = False
            wall["openingsAreaSource"] = "Not found in file"
            wall["qaFlags"].append("Opening elements could not be assigned to a wall")
    junction_data(walls, safe_float(options.get("junctionTolerance"), 0.05))
    if debug_out is not None:
        debug_out["openings"] = opening_debug
        debug_out["unassignedOpenings"] = unassigned_openings
    return group_walls(walls, project_id, source_file, batch_id, options)


def resolve_staging_json(path, project_id, batch_id, options):
    try:
        rows = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    except Exception as exc:
        emit_error(f"Could not read saved wall geometry for junction resolution: {exc}")
    walls = []
    row_by_key = {}
    for row_index, row in enumerate(rows):
        geometry = row.get("junctionGeometry") or []
        if not geometry:
            row["junctionResolved"] = False
            row["junctionType"] = "Other"
            row["qaFlags"] = sorted(set((row.get("qaFlags") or []) + ["Unresolved junction"]))
            continue
        row_key = f"row-{row_index}"
        row_by_key[row_key] = row
        wall_count = max(1, int(safe_float(row.get("wallCount"), 1)))
        for geometry_index, item in enumerate(geometry):
            key = str(item.get("id") or f"{row_key}-{geometry_index}")
            points = [(safe_float(point[0]), safe_float(point[1])) for point in item.get("centerlinePoints", []) if len(point) >= 2]
            direction = item.get("direction", (1, 0))
            wall = {
                "_key": key,
                "_rowKey": row_key,
                "wallRef": item.get("wallRef") or key,
                "wallName": row.get("wallName", ""),
                "wallType": row.get("wallType", ""),
                "shortGuid": row.get("shortGuid", ""),
                "length": optional_float(row.get("length")),
                "height": optional_float(row.get("height")),
                "thickness": optional_float(row.get("thickness")),
                "thicknessSource": row.get("thicknessSource", ""),
                "heightSource": row.get("heightSource", ""),
                "openingsArea": optional_float(row.get("openingsArea")) / wall_count if optional_float(row.get("openingsArea")) is not None else None,
                "openingsComplete": row.get("openingsComplete", row.get("openingsArea") is not None),
                "openingsAreaSource": row.get("openingsAreaSource", "Not found in file"),
                "openingRefs": item.get("openingRefs", []),
                "openingDetails": item.get("openingDetails", []),
                "levelName": item.get("levelName") or row.get("levelName") or "Unassigned level",
                "zone": item.get("zone") or row.get("zone") or "Unassigned zone",
                "measurementBasis": row.get("measurementBasis", "Centre-to-centre"),
                "junctionType": row.get("junctionType", "Other") if row.get("junctionManual") else "Other",
                "junctionCount": int(safe_float(row.get("junctionCount"))) if row.get("junctionManual") and geometry_index == 0 else 0,
                "junctionSource": row.get("junctionSource", "manual") if row.get("junctionManual") else "Not found in file",
                "junctionBreakdown": row.get("junctionBreakdown", []) if row.get("junctionManual") and geometry_index == 0 else [],
                "junctionManual": bool(row.get("junctionManual")),
                "junctionResolved": row.get("junctionResolved", False) if row.get("junctionManual") else False,
                "manualCorrection": safe_float(row.get("manualCorrection")) if not row.get("junctionManual") or geometry_index == 0 else 0,
                "direction": direction,
                "centerlinePoints": points,
                "qaFlags": [flag for flag in row.get("qaFlags", []) if flag != "Unresolved junction"],
                "duplicateDecisions": row.get("duplicateDecisions", []),
                "confidence": row.get("confidence", "MEDIUM"),
            }
            walls.append(wall)
    if walls:
        junction_data(walls, safe_float(options.get("junctionTolerance"), 0.05))
    for wall in walls:
        if wall.get("junctionManual"):
            wall["qaFlags"] = sorted(set(wall["qaFlags"] + ["MANUAL"]))
        row = row_by_key[wall["_rowKey"]]
        wall["wallClass"] = row.get("wallClass", "LONG")
        wall["sourceFile"] = row.get("sourceFile", "")
        wall["importBatchId"] = row.get("importBatchId", batch_id)
    resolved = group_walls(walls, project_id, rows[0].get("sourceFile", "") if rows else "", batch_id, options)
    unresolved_rows = [row for row in rows if not row.get("junctionGeometry")]
    resolved.extend(unresolved_rows)
    return resolved


def ifc_value_map(element, get_psets):
    try:
        return get_psets(element, psets_only=False, qtos_only=False)
    except Exception:
        return {}


def ifc_qto_map(element, get_psets):
    try:
        return get_psets(element, psets_only=False, qtos_only=True)
    except Exception:
        return {}


def flatten_ifc_props(psets):
    flat = {}
    for set_name, values in (psets or {}).items():
        if isinstance(values, dict):
            for key, value in values.items():
                if key != "id": flat[key] = value
    return flat


def ifc_point_chain(curve):
    if not curve: return []
    kind = curve.is_a()
    if kind == "IfcPolyline":
        return [(safe_float(point.Coordinates[0]), safe_float(point.Coordinates[1])) for point in curve.Points]
    if kind == "IfcIndexedPolyCurve":
        points = curve.Points.CoordList
        return [(safe_float(point[0]), safe_float(point[1])) for point in points]
    if kind == "IfcCompositeCurve":
        result = []
        for segment in curve.Segments:
            part = ifc_point_chain(segment.ParentCurve)
            result.extend(part if not result else part[1:])
        return result
    return []


def ifc_axis_points(wall, scale, get_local_placement=None):
    rep = getattr(wall, "Representation", None)
    if not rep: return []
    placement = None
    try:
        if get_local_placement and getattr(wall, "ObjectPlacement", None):
            placement = get_local_placement(wall.ObjectPlacement)
    except Exception:
        placement = None
    for shape in rep.Representations:
        if getattr(shape, "RepresentationIdentifier", "") == "Axis":
            for item in shape.Items:
                points = ifc_point_chain(item)
                if len(points) >= 2:
                    if placement is not None:
                        return [((placement[0][0] * x + placement[0][1] * y + placement[0][3]) * scale,
                                 (placement[1][0] * x + placement[1][1] * y + placement[1][3]) * scale) for x, y in points]
                    return [(x * scale, y * scale) for x, y in points]
    return []


def get_material_layer_thickness(wall, scale):
    for rel in getattr(wall, "HasAssociations", []) or []:
        if rel.is_a("IfcRelAssociatesMaterial"):
            material = rel.RelatingMaterial
            if material.is_a("IfcMaterialLayerSetUsage"):
                layer_set = getattr(material, "ForLayerSet", None) or getattr(material, "LayerSet", None)
                if layer_set and hasattr(layer_set, "MaterialLayers"):
                    thickness = sum_material_layers(
                        (getattr(layer, "LayerThickness", 0) for layer in layer_set.MaterialLayers),
                        scale,
                    )
                    if thickness[0]:
                        return thickness
            elif material.is_a("IfcMaterialLayerSet"):
                thickness = sum_material_layers(
                    (getattr(layer, "LayerThickness", 0) for layer in material.MaterialLayers),
                    scale,
                )
                if thickness[0]:
                    return thickness
    return 0, None


def get_type_object(wall):
    for rel in getattr(wall, "IsDefinedBy", []) or []:
        if rel.is_a("IfcRelDefinesByType"):
            type_obj = getattr(rel, "RelatingType", None)
            if type_obj:
                return type_obj
    return None


def ifc_thickness_property(entity, scale, get_psets, source):
    if entity is None:
        return 0, None
    for property_map in (ifc_qto_map(entity, get_psets), ifc_value_map(entity, get_psets)):
        properties = flatten_ifc_props(property_map)
        for raw_value in values_from(properties, ["Width", "Thickness", "OverallWidth"]):
            value = safe_float(raw_value, float("nan")) * scale
            if valid_thickness(value):
                return value, source
    return 0, None


def convex_hull(points):
    points = sorted(set(points))
    if len(points) <= 2:
        return points

    def cross(origin, first, second):
        return (first[0] - origin[0]) * (second[1] - origin[1]) - (first[1] - origin[1]) * (second[0] - origin[0])

    lower = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def minimum_oriented_horizontal_dimension(points):
    hull = convex_hull(points)
    if len(hull) < 3:
        return 0
    minimum_area = float("inf")
    minimum_dimension = 0
    for index, first in enumerate(hull):
        second = hull[(index + 1) % len(hull)]
        dx, dy = second[0] - first[0], second[1] - first[1]
        length = math.hypot(dx, dy)
        if length == 0:
            continue
        ux, uy = dx / length, dy / length
        along = [x * ux + y * uy for x, y in hull]
        across = [-x * uy + y * ux for x, y in hull]
        width = max(along) - min(along)
        depth = max(across) - min(across)
        area = width * depth
        if area < minimum_area:
            minimum_area = area
            minimum_dimension = min(width, depth)
    return minimum_dimension


def principal_horizontal_axis(vertices):
    if len(vertices) < 3:
        return None
    center_x = sum(point[0] for point in vertices) / len(vertices)
    center_y = sum(point[1] for point in vertices) / len(vertices)
    xx = sum((point[0] - center_x) ** 2 for point in vertices)
    yy = sum((point[1] - center_y) ** 2 for point in vertices)
    xy = sum((point[0] - center_x) * (point[1] - center_y) for point in vertices)
    angle = 0.5 * math.atan2(2 * xy, xx - yy)
    return math.cos(angle), math.sin(angle)


def mesh_wall_measurements(vertices, axis_points=None):
    if len(vertices) < 3:
        return None
    axis_points = axis_points or []
    if len(axis_points) >= 2:
        dx = axis_points[-1][0] - axis_points[0][0]
        dy = axis_points[-1][1] - axis_points[0][1]
        axis_length = sum(distance(a, b) for a, b in zip(axis_points, axis_points[1:]))
        chord_length = math.hypot(dx, dy)
        axis = (dx / chord_length, dy / chord_length) if chord_length else None
    else:
        axis = principal_horizontal_axis(vertices)
        axis_length = 0
    if axis is None:
        return None
    ux, uy = axis
    along = [point[0] * ux + point[1] * uy for point in vertices]
    across = [-point[0] * uy + point[1] * ux for point in vertices]
    z_values = [point[2] for point in vertices]
    start, end = min(along), max(along)
    across_mid = (min(across) + max(across)) / 2
    centerline = [
        (ux * along_value - uy * across_mid, uy * along_value + ux * across_mid)
        for along_value in (start, end)
    ]
    return {
        "centerlinePoints": axis_points or centerline,
        "length": axis_length or end - start,
        "thickness": max(across) - min(across),
        "height": max(z_values) - min(z_values),
        "direction": axis,
        "curvedAxis": len(axis_points) > 2,
        "center": (
            sum(point[0] for point in vertices) / len(vertices),
            sum(point[1] for point in vertices) / len(vertices),
        ),
    }


def ifc_geometry_vertices(entity, scale):
    try:
        import ifcopenshell.geom
        settings = ifcopenshell.geom.settings()
        settings.set("use-world-coords", True)
        settings.set("disable-opening-subtractions", True)
        shape = ifcopenshell.geom.create_shape(settings, entity)
        vertices = getattr(shape.geometry, "verts", None) or []
        points = [
            (vertices[index], vertices[index + 1], vertices[index + 2])
            for index in range(0, len(vertices) - 2, 3)
        ]
        return points, "" if len(points) >= 3 else "Geometry engine returned fewer than three vertices."
    except ImportError as exc:
        return [], f"IfcOpenShell geometry engine unavailable: {exc}"
    except Exception as exc:
        return [], f"Geometry extraction failed: {type(exc).__name__}: {exc}"


def normalized_mesh_candidates(vertices, axis_points, scale):
    candidates = []
    for candidate in (vertices, [(x * scale, y * scale, z * scale) for x, y, z in vertices]):
        measured = mesh_wall_measurements(candidate, axis_points)
        if measured:
            candidates.append(measured)
    return candidates


def choose_wall_measurement(candidates, axis_points):
    valid = []
    for measured in candidates:
        thickness = optional_float(measured.get("thickness"))
        height = optional_float(measured.get("height"))
        length = optional_float(measured.get("length"))
        if length is not None and length >= 0.05 and valid_thickness(thickness) and valid_height(height):
            valid.append(measured)
    if not valid:
        return None
    if len(valid) == 1:
        return valid[0]
    if len(axis_points) >= 2:
        axis_start = (axis_points[0][0], axis_points[0][1])
        axis_end = (axis_points[-1][0], axis_points[-1][1])
        def axis_error(measured):
            points = measured.get("centerlinePoints") or []
            if len(points) < 2:
                return float("inf")
            return distance(points[0], axis_start) + distance(points[-1], axis_end)
        return min(valid, key=axis_error)
    return min(valid, key=lambda measured: abs(optional_float(measured.get("thickness")) - 0.2))


def ifc_walls(path, project_id, source_file, batch_id, options):
    try:
        import ifcopenshell
        import ifcopenshell.util.element
        import ifcopenshell.util.placement
        import ifcopenshell.util.unit
    except ImportError:
        emit_error("IFC extraction requires IfcOpenShell. Install project requirements with: python -m pip install -r requirements-bim.txt")
    try:
        model = ifcopenshell.open(str(path))
        scale = ifcopenshell.util.unit.calculate_unit_scale(model)
    except Exception as exc:
        emit_error(f"IfcOpenShell could not open this IFC file: {exc}")
    allow_assumed = options.get("allowAssumedValues") is True
    default_thickness = optional_float(options.get("defaultThickness"))
    default_height = optional_float(options.get("defaultHeight"))
    exclude_curtain_walls = options.get("excludeCurtainWalls", True)
    storeys = {str(getattr(s, "Name", "")): s for s in model.by_type("IfcBuildingStorey")}
    storey_elevations = {name: safe_float(getattr(level, "Elevation", 0)) * scale for name, level in storeys.items()}
    spatial = {}
    for rel in model.by_type("IfcRelContainedInSpatialStructure"):
        container = getattr(rel, "RelatingStructure", None)
        if container and container.is_a("IfcBuildingStorey"):
            for element in rel.RelatedElements: spatial[element.id()] = container
    walls = []
    wall_by_id = {}
    wall_entities = model.by_type("IfcWall") + model.by_type("IfcWallStandardCase")
    seen_wall_ids = set()
    for index, entity in enumerate(wall_entities):
        if not entity or str(entity.id()) in seen_wall_ids:
            continue
        seen_wall_ids.add(str(entity.id()))
        if exclude_curtain_walls and entity.is_a("IfcCurtainWall"):
            continue
        psets = ifc_value_map(entity, ifcopenshell.util.element.get_psets)
        props = flatten_ifc_props(psets)
        qtos = flatten_ifc_props(ifc_qto_map(entity, ifcopenshell.util.element.get_psets))
        axis_points = ifc_axis_points(entity, scale, ifcopenshell.util.placement.get_local_placement)
        vertices, geometry_error = ifc_geometry_vertices(entity, scale)
        measured = choose_wall_measurement(
            normalized_mesh_candidates(vertices, axis_points, scale),
            axis_points,
        ) if vertices else None
        if measured is None and len(axis_points) >= 2:
            axis_length = sum(distance(a, b) for a, b in zip(axis_points, axis_points[1:]))
            if axis_length > 0:
                dx = axis_points[-1][0] - axis_points[0][0]
                dy = axis_points[-1][1] - axis_points[0][1]
                norm = math.hypot(dx, dy) or 1
                measured = {
                    "centerlinePoints": axis_points,
                    "length": axis_length,
                    "thickness": None,
                    "height": None,
                    "direction": (dx / norm, dy / norm),
                }
        points = measured.get("centerlinePoints", []) if measured else []
        length = optional_float(measured.get("length")) if measured else None
        length_source = "geometry_mesh" if vertices and length is not None else "geometry_axis" if length is not None else "not_found"
        geometry_thickness = optional_float(measured.get("thickness")) if measured else None
        geometry_height = optional_float(measured.get("height")) if measured else None
        thickness, thickness_source = resolve_thickness(
            [(geometry_thickness, "geometry_mesh")],
            allow_assumed,
            default_thickness,
        )
        height, height_source = resolve_height(
            [(geometry_height, "geometry_mesh")],
            allow_assumed,
            default_height,
        )
        level = spatial.get(entity.id())
        level_name = str(getattr(level, "Name", "Unassigned level")) if level else "Unassigned level"
        flags = []
        if measured and measured.get("curvedAxis"):
            flags.append("Curved wall axis sampled from IFC axis geometry")
        type_obj = get_type_object(entity)
        layer_candidates = [
            get_material_layer_thickness(entity, scale),
            get_material_layer_thickness(type_obj, scale) if type_obj else (0, None),
        ]
        property_candidates = [
            ifc_thickness_property(entity, scale, ifcopenshell.util.element.get_psets, "properties"),
            ifc_thickness_property(type_obj, scale, ifcopenshell.util.element.get_psets, "type_properties") if type_obj else (0, None),
        ]
        if geometry_thickness is not None:
            if any(value and abs(geometry_thickness - value) > 0.03 for value, _ in layer_candidates):
                flags.append("Geometry thickness differs from material layer thickness")
            if any(value and abs(geometry_thickness - value) > 0.03 for value, _ in property_candidates):
                flags.append("Geometry thickness differs from IFC thickness property")
        qto_lengths = [optional_float(value) for value in values_from(qtos, ["Length", "NetLength", "GrossLength"])]
        qto_lengths = [value * scale for value in qto_lengths if value is not None]
        if length is not None and qto_lengths and min(abs(length - value) for value in qto_lengths) > max(0.05, length * 0.05):
            flags.append("Geometry length differs from quantity-set length")
        qto_heights = [optional_float(value) for value in values_from(qtos, ["Height", "NetHeight", "GrossHeight"])]
        qto_heights = [value * scale for value in qto_heights if value is not None]
        if height is not None and qto_heights and min(abs(height - value) for value in qto_heights) > max(0.05, height * 0.05):
            flags.append("Geometry height differs from quantity-set height")
        if geometry_error:
            flags.append(f"Wall geometry unavailable: {geometry_error}")
        if not points:
            flags.append("Centreline geometry unavailable")
        if length is None:
            flags.append("Missing length: Not found in file geometry")
        if thickness is None:
            flags.append("Missing thickness: Not found in file")
        if height is None:
            flags.append("Missing height: Not found in file")
        if thickness_source == "assumed":
            flags.append(f"Thickness assumed {thickness:.3f} m")
        if height_source == "assumed":
            flags.append(f"Height assumed {height:.3f} m")
        
        # Wall name and type for QA panel
        wall_name = str(getattr(entity, "Name", "")) or f"Wall {index + 1}"
        wall_type = "IfcWallStandardCase" if entity.is_a("IfcWallStandardCase") else "IfcWall"
        short_guid = str(getattr(entity, "GlobalId", ""))[:8] if hasattr(entity, "GlobalId") else f"W{index}"
        
        direction = measured.get("direction", (0, 0)) if measured else (0, 0)
        walls.append({
            "_key": str(entity.id()),
            "wallRef": str(getattr(entity, "GlobalId", "") or f"IFC-WALL-{index + 1}"),
            "wallName": wall_name,
            "wallType": wall_type,
            "shortGuid": short_guid,
            "length": length,
            "lengthSource": length_source,
            "height": height,
            "heightSource": height_source,
            "thickness": thickness,
            "thicknessSource": thickness_source,
            "levelName": level_name,
            "zone": str(getattr(level, "LongName", "") or "Building") if level else "Building",
            "openingsArea": 0.0,
            "openingsComplete": True,
            "openingsAreaSource": "geometry",
            "openingCount": 0,
            "openingRefs": [],
            "openingDetails": [],
            "measurementBasis": "Centre-to-centre",
            "junctionType": "Other",
            "junctionCount": 0,
            "manualCorrection": 0,
            "direction": direction,
            "centerlinePoints": points,
            "qaFlags": flags,
            "confidence": "HIGH" if measured else "LOW",
        })
        wall_by_id[str(entity.id())] = walls[-1]
    void_hosts = defaultdict(list)
    for rel in model.by_type("IfcRelVoidsElement"):
        host = getattr(rel, "RelatingBuildingElement", None)
        opening = getattr(rel, "RelatedOpeningElement", None)
        if host and opening:
            void_hosts[str(opening.id())].append(str(host.id()))
    fills_by_opening = defaultdict(list)
    filled_entities = set()
    for rel in model.by_type("IfcRelFillsElement"):
        opening = getattr(rel, "RelatingOpeningElement", None)
        filling = getattr(rel, "RelatedBuildingElement", None)
        if opening and filling:
            fills_by_opening[str(opening.id())].append(filling)
            filled_entities.add(str(filling.id()))
    door_entities = model.by_type("IfcDoor")
    window_entities = model.by_type("IfcWindow")
    opening_entities = model.by_type("IfcOpeningElement")
    opening_debug = []
    unassigned_openings = []
    def assign_opening(opening_key, candidates, relation_host_ids, opening_type):
        records = []
        for candidate in candidates:
            vertices, geometry_error = ifc_geometry_vertices(candidate, scale)
            center = tuple(sum(point[index] for point in vertices) / len(vertices) for index in range(3)) if vertices else None
            geometry_host = nearest_opening_host({"center": center}, walls) if center else None
            records.append((candidate, vertices, geometry_error, center, geometry_host))
        geometry_record = next((record for record in records if record[4] is not None), None)
        relation_hosts = [wall_by_id[key] for key in relation_host_ids if key in wall_by_id]
        host = geometry_record[4] if geometry_record else relation_hosts[0] if relation_hosts else None
        if host is None:
            unassigned_openings.append(opening_key)
            opening_debug.append({
                "id": opening_key,
                "type": opening_type,
                "host": None,
                "assigned": False,
                "source": "Not found in file",
                "areaM2": None,
                "reason": "Could not identify a host wall from geometry or model relations.",
            })
            return
        relation_host = relation_hosts[0] if relation_hosts else None
        host_source = "geometry" if geometry_record else "model relations" if relation_host else "Not found in file"
        if geometry_record and relation_host is not None and relation_host is not host:
            host["qaFlags"].append("Opening host relation conflicts with geometry")
        dimensions = None
        geometry_error = ""
        for _, vertices, error, _, _ in records:
            dimensions = choose_opening_dimensions(vertices, host, scale) if vertices else None
            if dimensions and dimensions["width"] > 0 and dimensions["height"] > 0:
                break
            geometry_error = error or geometry_error
        host["openingCount"] += 1
        if dimensions is None or dimensions["area"] <= 0:
            host["openingsComplete"] = False
            host["openingsAreaSource"] = "Not found in file"
            host["qaFlags"].append(f"{opening_type} geometry not found")
            detail = {
                "id": opening_key,
                "type": opening_type,
                "host": host["wallRef"],
                "storey": host["levelName"],
                "assigned": True,
                "source": host_source,
                "widthM": None,
                "heightM": None,
                "areaM2": None,
                "reason": geometry_error or "Opening width or height could not be derived from geometry.",
            }
            host["openingRefs"].append(opening_key)
            host["openingDetails"].append(detail)
            opening_debug.append(detail)
            return
        host["openingsArea"] += dimensions["area"]
        host["openingsAreaSource"] = "geometry"
        detail = {
            "id": opening_key,
            "type": opening_type,
            "host": host["wallRef"],
            "storey": host["levelName"],
            "assigned": True,
            "source": "geometry",
            "hostSource": host_source,
            "widthM": dimensions["width"],
            "heightM": dimensions["height"],
            "areaM2": dimensions["area"],
        }
        host["openingRefs"].append(opening_key)
        host["openingDetails"].append(detail)
        opening_debug.append(detail)

    for opening in opening_entities:
        key = str(opening.id())
        filling_candidates = fills_by_opening.get(key, [])
        filling_type = next(
            ("Door" if candidate.is_a("IfcDoor") else "Window" for candidate in filling_candidates if candidate.is_a("IfcDoor") or candidate.is_a("IfcWindow")),
            "Opening",
        )
        assign_opening(
            str(getattr(opening, "GlobalId", "") or key),
            [opening, *filling_candidates],
            void_hosts.get(key, []),
            filling_type,
        )
    for entity, kind in [(item, "Door") for item in door_entities] + [(item, "Window") for item in window_entities]:
        if str(entity.id()) in filled_entities:
            continue
        assign_opening(
            str(getattr(entity, "GlobalId", "") or entity.id()),
            [entity],
            [],
            kind,
        )
    if unassigned_openings:
        for wall in walls:
            wall["openingsComplete"] = False
            wall["openingsArea"] = None
            wall["openingsAreaSource"] = "Not found in file"
            wall["qaFlags"].append(f"{len(unassigned_openings)} opening elements could not be assigned to a wall")
    ifc_connections = defaultdict(dict)
    for rel in model.by_type("IfcRelConnectsPathElements"):
        one = getattr(rel, "RelatingElement", None); two = getattr(rel, "RelatedElement", None)
        if not one or not two:
            continue
        pair = tuple(sorted((str(one.id()), str(two.id()))))
        relation_types = {
            str(one.id()): {str(getattr(rel, "RelatingConnectionType", "")).upper().split(".")[-1].strip(" '\"")},
            str(two.id()): {str(getattr(rel, "RelatedConnectionType", "")).upper().split(".")[-1].strip(" '\"")},
        }
        for wall_id, types in relation_types.items():
            ifc_connections[pair].setdefault(wall_id, set()).update(types)
    junction_nodes = junction_data(walls, safe_float(options.get("junctionTolerance"), 0.05), ifc_connections)
    rows = group_walls(walls, project_id, source_file, batch_id, options, low_confidence=False)
    assumed_thickness = sum(1 for w in walls if w.get("thicknessSource") == "assumed")
    assumed_height = sum(1 for w in walls if w.get("heightSource") == "assumed")
    total_walls = len(walls)
    wall_ref_by_id = {str(entity.id()): str(getattr(entity, "GlobalId", "") or entity.id()) for entity in wall_entities if entity}
    debug_report = {
        "format": "IFC",
        "units": "project units",
        "scaleToMetres": scale,
        "counts": {
            "walls": len(walls),
            "doors": len(door_entities),
            "windows": len(window_entities),
            "openings": len(opening_entities),
            "voidRelations": len(model.by_type("IfcRelVoidsElement")),
            "fillRelations": len(model.by_type("IfcRelFillsElement")),
            "pathConnections": len(model.by_type("IfcRelConnectsPathElements")),
            "unassignedOpenings": len(unassigned_openings),
        },
        "sampleWalls": [{
            "wallRef": wall["wallRef"],
            "start": wall["centerlinePoints"][0] if wall["centerlinePoints"] else None,
            "end": wall["centerlinePoints"][-1] if wall["centerlinePoints"] else None,
            "length": wall["length"],
            "thickness": wall["thickness"],
            "height": wall["height"],
            "openingArea": wall["openingsArea"],
            "storey": wall["levelName"],
        } for wall in walls[:5]],
        "junctionCandidates": [{
            **node,
            "walls": [wall_ref_by_id.get(key, key) for key in node["walls"]],
            "owner": wall_ref_by_id.get(node["owner"], node["owner"]),
        } for node in junction_nodes],
        "openings": opening_debug,
        "warnings": [
            "Opening elements could not be assigned: " + ", ".join(unassigned_openings)
        ] if unassigned_openings else [],
        "stageTotals": {
            "walls": len(walls),
            "openingArea": sum(wall["openingsArea"] or 0 for wall in walls),
            "junctions": len(junction_nodes),
            "stagingRows": len(rows),
        },
    }
    audit = [
        f"IFC geometry normalized with unit scale {scale:g} to metres; geometry values take priority over quantity and property sets.",
        f"Detected {len(door_entities)} doors, {len(window_entities)} windows, and {len(opening_entities)} opening elements.",
        f"Resolved {len(junction_nodes)} physical junctions per storey; IFC path relations are used first and checked against geometry.",
        f"Derived wall length, thickness, and height from world-coordinate meshes; assumed values enabled: {allow_assumed}.",
    ]
    if exclude_curtain_walls:
        audit.append("Curtain walls (IfcCurtainWall) excluded from takeoff.")
    if assumed_thickness > 0 or assumed_height > 0:
        pct = (assumed_thickness + assumed_height) / (total_walls * 2) * 100 if total_walls > 0 else 0
        audit.append(f"Assumed values used: {assumed_thickness} walls thickness, {assumed_height} walls height ({pct:.1f}% of values).")
    if unassigned_openings:
        audit.append(f"Extraction incomplete: {len(unassigned_openings)} opening elements could not be assigned geometrically.")
    if walls and not junction_nodes:
        audit.append("No physical junctions were resolved; review the model geometry and junction candidates.")
    return rows, audit, debug_report


def unit_factor_from_insunits(code):
    return {1: .0254, 2: .3048, 4: .001, 5: .01, 6: 1.0, 8: .0000254, 9: .0000254, 10: .9144}.get(code)


def matches_layer(layer, patterns):
    return any(fnmatch.fnmatchcase(layer.lower(), str(pattern).lower()) for pattern in patterns or [])


def dxf_walls(path, project_id, source_file, batch_id, options):
    try:
        import ezdxf
    except ImportError:
        emit_error("DXF extraction requires ezdxf. Install project requirements with: python -m pip install -r requirements-bim.txt")
    try:
        doc = ezdxf.readfile(str(path)); msp = doc.modelspace()
    except Exception as exc:
        emit_error(f"ezdxf could not open this DXF file: {exc}")
    raw_unit = safe_float(doc.header.get("$INSUNITS", 0), 0)
    factor = unit_factor_from_insunits(int(raw_unit)) or unit_factor_from_insunits({"mm": 4, "m": 6, "ft": 2, "in": 1}.get(str(options.get("unitOverride", "")).lower(), 0))
    if not factor: emit_error("DXF units are unknown. Set the unit override to mm, m, ft or in before import.")
    layers = options.get("layerMap") or {}
    wall_patterns = layers.get("walls", ["WALL", "A-WALL", "*WALL*"])
    door_patterns = layers.get("doors", ["*DOOR*"])
    window_patterns = layers.get("windows", ["*WINDOW*"])
    allow_assumed = options.get("allowAssumedValues") is True
    default_thickness = optional_float(layers.get("defaultThickness"))
    default_height = optional_float(layers.get("defaultHeight"))
    raw_segments = []
    walls = []
    openings = []

    def add_wall(centerline, length, thickness, height, layer, ref, geometry_source):
        direction_length = math.hypot(centerline[-1][0] - centerline[0][0], centerline[-1][1] - centerline[0][1])
        direction = (
            (centerline[-1][0] - centerline[0][0]) / direction_length,
            (centerline[-1][1] - centerline[0][1]) / direction_length,
        ) if direction_length else (0, 0)
        resolved_thickness, thickness_source = resolve_thickness(
            [(thickness, geometry_source)] if thickness is not None else [],
            allow_assumed,
            default_thickness,
        )
        resolved_height, height_source = resolve_height(
            [(height, geometry_source)] if height is not None else [],
            allow_assumed,
            default_height,
        )
        flags = ["CAD 2D takeoff requires review"]
        if resolved_thickness is None:
            flags.append("Missing thickness: Not found in file")
        if resolved_height is None:
            flags.append("Missing height: Not found in file")
        walls.append({
            "_key": ref,
            "wallRef": ref,
            "wallName": f"DXF wall {ref}",
            "wallType": "DXF wall",
            "length": length,
            "lengthSource": "geometry",
            "height": resolved_height,
            "heightSource": height_source,
            "thickness": resolved_thickness,
            "thicknessSource": thickness_source,
            "openingsArea": 0.0,
            "openingsComplete": True,
            "openingsAreaSource": "geometry",
            "openingRefs": [],
            "openingDetails": [],
            "levelName": "2D plan",
            "zone": layer,
            "measurementBasis": "Centre-to-centre",
            "junctionType": "Other",
            "junctionCount": 0,
            "manualCorrection": 0,
            "direction": direction,
            "centerlinePoints": centerline,
            "qaFlags": flags,
            "confidence": "LOW",
        })

    for entity in msp:
        layer = entity.dxf.layer
        kind = entity.dxftype()
        pts = []
        closed = False
        if kind == "LINE":
            pts = [(entity.dxf.start.x * factor, entity.dxf.start.y * factor, entity.dxf.start.z * factor), (entity.dxf.end.x * factor, entity.dxf.end.y * factor, entity.dxf.end.z * factor)]
        elif kind in ("LWPOLYLINE", "POLYLINE"):
            try:
                pts = [(point[0] * factor, point[1] * factor, safe_float(entity.dxf.get("elevation"), 0) * factor) for point in entity.get_points("xy")]
            except Exception:
                pts = [(vertex.dxf.location.x * factor, vertex.dxf.location.y * factor, vertex.dxf.location.z * factor) for vertex in entity.vertices]
            closed = bool(getattr(entity, "closed", False) or getattr(entity, "is_closed", False))
        if matches_layer(layer, wall_patterns) and len(pts) >= 2:
            if closed and len(pts) >= 3:
                outline = pts[:-1] if pts[0] == pts[-1] else pts
                measurements = mesh_wall_measurements(outline, [])
                if measurements:
                    thickness = measurements["thickness"] if valid_thickness(measurements["thickness"]) else None
                    height = max(point[2] for point in outline) - min(point[2] for point in outline)
                    add_wall(measurements["centerlinePoints"], measurements["length"], thickness, height if valid_height(height) else None, layer, f"DXF-{entity.dxf.handle}", "geometry")
            else:
                for a, b in zip(pts, pts[1:]):
                    length = distance(a, b)
                    if length > 0:
                        raw_segments.append({"a": a, "b": b, "length": length, "layer": layer, "handle": entity.dxf.handle})
        elif matches_layer(layer, door_patterns + window_patterns):
            height = None
            width = None
            width_source = ""
            center = None
            opening_vertices = []
            if kind in ("LWPOLYLINE", "POLYLINE") and closed and len(pts) >= 3:
                opening_vertices = pts
                center = (
                    (min(point[0] for point in pts) + max(point[0] for point in pts)) / 2,
                    (min(point[1] for point in pts) + max(point[1] for point in pts)) / 2,
                    (min(point[2] for point in pts) + max(point[2] for point in pts)) / 2,
                )
                z_extent = max(point[2] for point in pts) - min(point[2] for point in pts)
                height = z_extent if valid_height(z_extent) else None
            elif kind == "INSERT":
                attributes = {attribute.dxf.tag.upper(): str(attribute.dxf.text).strip() for attribute in entity.attribs}
                width_attribute = optional_float(attributes.get("WIDTH") or attributes.get("OPENING_WIDTH"))
                height_attribute = optional_float(attributes.get("HEIGHT") or attributes.get("OPENING_HEIGHT") or attributes.get("DOOR_HEIGHT") or attributes.get("WINDOW_HEIGHT"))
                width = width_attribute * factor if width_attribute is not None else None
                width_source = "file" if width_attribute is not None else ""
                height = height_attribute * factor if height_attribute is not None else None
                try:
                    from ezdxf import bbox
                    bounds = bbox.extents([entity])
                    if bounds.has_data:
                        points = [(point.x * factor, point.y * factor, point.z * factor) for point in (bounds.extmin, bounds.extmax)]
                        opening_vertices = points
                        center = tuple((points[0][index] + points[1][index]) / 2 for index in range(3))
                        z_extent = points[1][2] - points[0][2]
                        if height is None and valid_height(z_extent):
                            height = z_extent
                except Exception:
                    pass
            if center is not None:
                opening_type = "Door" if matches_layer(layer, door_patterns) else "Window"
                openings.append({"ref": f"DXF-{entity.dxf.handle}", "type": opening_type, "layer": layer, "center": center, "vertices": opening_vertices, "width": width, "widthSource": width_source, "height": height})

    used = set()
    for index, first in enumerate(raw_segments):
        if index in used:
            continue
        ax, ay = first["b"][0] - first["a"][0], first["b"][1] - first["a"][1]
        first_length = math.hypot(ax, ay)
        ux, uy = ax / first_length, ay / first_length
        first_perp = (-uy, ux)
        first_mid = (first["a"][0] + first["b"][0]) / 2, (first["a"][1] + first["b"][1]) / 2
        match = None
        for other_index in range(index + 1, len(raw_segments)):
            if other_index in used or raw_segments[other_index]["layer"] != first["layer"]:
                continue
            second = raw_segments[other_index]
            sx, sy = second["b"][0] - second["a"][0], second["b"][1] - second["a"][1]
            second_length = math.hypot(sx, sy)
            if second_length <= 0 or abs((sx / second_length) * ux + (sy / second_length) * uy) < 0.995:
                continue
            offsets = [
                (point[0] - first_mid[0]) * first_perp[0] + (point[1] - first_mid[1]) * first_perp[1]
                for point in (second["a"], second["b"])
            ]
            thickness = abs(sum(offsets) / 2)
            if not 0.05 <= thickness <= 1 or abs(offsets[0] - offsets[1]) > 0.05:
                continue
            first_projection = sorted(((point[0] - first["a"][0]) * ux + (point[1] - first["a"][1]) * uy) for point in (first["a"], first["b"]))
            second_projection = sorted(((point[0] - first["a"][0]) * ux + (point[1] - first["a"][1]) * uy) for point in (second["a"], second["b"]))
            overlap_start = max(first_projection[0], second_projection[0])
            overlap_end = min(first_projection[1], second_projection[1])
            overlap = overlap_end - overlap_start
            if overlap <= 0 or overlap / min(first_length, second_length) < 0.9:
                continue
            across_first = (first["a"][0] * first_perp[0] + first["a"][1] * first_perp[1] + first["b"][0] * first_perp[0] + first["b"][1] * first_perp[1]) / 2
            across_second = across_first + sum(offsets) / 2
            center_across = (across_first + across_second) / 2
            centerline = [
                (first["a"][0] + ux * along + first_perp[0] * (center_across - across_first),
                 first["a"][1] + uy * along + first_perp[1] * (center_across - across_first))
                for along in (overlap_start, overlap_end)
            ]
            match = (other_index, centerline, overlap, thickness)
            break
        if match:
            other_index, centerline, length, thickness = match
            used.add(index)
            used.add(other_index)
            add_wall(centerline, length, thickness, None, first["layer"], f"DXF-{first['handle']}-{raw_segments[other_index]['handle']}", "geometry")
        else:
            used.add(index)
            add_wall([first["a"][:2], first["b"][:2]], first_length, None, None, first["layer"], f"DXF-{first['handle']}", "geometry")

    for opening in openings:
        host = nearest_opening_host(opening, walls)
        if host is None:
            opening["assigned"] = False
            opening.update({
                "host": None,
                "widthM": None,
                "heightM": None,
                "areaM2": None,
                "source": "Not found in file",
                "reason": "Could not identify a host wall from geometry.",
            })
            continue
        width = opening.get("width")
        height = opening.get("height")
        if opening.get("widthSource") != "file" and opening.get("vertices"):
            points = host.get("centerlinePoints") or []
            if len(points) >= 2:
                dx, dy = points[-1][0] - points[0][0], points[-1][1] - points[0][1]
                axis_length = math.hypot(dx, dy)
                if axis_length:
                    ux, uy = dx / axis_length, dy / axis_length
                    projections = [point[0] * ux + point[1] * uy for point in opening["vertices"]]
                    width = max(projections) - min(projections)
        if height is None and opening.get("vertices"):
            z_extent = max(point[2] for point in opening["vertices"]) - min(point[2] for point in opening["vertices"])
            height = z_extent if valid_height(z_extent) else None
        if width is not None and height is not None:
            area = width * height
            host["openingsArea"] += area
            host["openingCount"] = host.get("openingCount", 0) + 1
            source = "geometry" if opening.get("widthSource") != "file" else "file"
            host["openingsAreaSource"] = source
            reason = None
        else:
            host["openingsArea"] = None
            host["openingsComplete"] = False
            host["openingsAreaSource"] = "Not found in file"
            host["qaFlags"].append("Gap without element, review: opening height not found in file")
            host["openingCount"] = host.get("openingCount", 0) + 1
            area = None
            source = "Not found in file"
            reason = "Opening width or height could not be derived from file geometry or attributes."
        opening["assigned"] = True
        opening["host"] = host["wallRef"]
        opening["storey"] = host["levelName"]
        opening["widthM"] = width
        opening["heightM"] = height
        opening["areaM2"] = area
        opening["source"] = source
        if reason:
            opening["reason"] = reason
        host["openingRefs"].append(opening["ref"])
        host["openingDetails"].append({
            "id": opening["ref"],
            "type": opening["type"],
            "host": host["wallRef"],
            "storey": host["levelName"],
            "assigned": True,
            "source": source,
            "widthM": width,
            "heightM": height,
            "areaM2": area,
            **({"reason": reason} if reason else {}),
        })
    unassigned_openings = [opening["ref"] for opening in openings if not opening.get("assigned")]
    if unassigned_openings:
        for wall in walls:
            wall["openingsArea"] = None
            wall["openingsComplete"] = False
            wall["openingsAreaSource"] = "Not found in file"
            wall["qaFlags"].append("Opening elements could not be assigned to a wall")
    junction_nodes = junction_data(walls, safe_float(options.get("junctionTolerance"), .05))
    rows = group_walls(walls, project_id, source_file, batch_id, options, low_confidence=True)
    for row in rows: row["confidence"] = "LOW"
    debug_report = {
        "format": "DXF",
        "units": "INSUNITS" if raw_unit else "unit override",
        "scaleToMetres": factor,
        "counts": {"walls": len(walls), "doors": sum(matches_layer(item["layer"], door_patterns) for item in openings), "windows": sum(matches_layer(item["layer"], window_patterns) for item in openings), "openings": len(openings), "unassignedOpenings": len(unassigned_openings)},
        "sampleWalls": [{
            "wallRef": wall["wallRef"],
            "start": wall["centerlinePoints"][0] if wall["centerlinePoints"] else None,
            "end": wall["centerlinePoints"][-1] if wall["centerlinePoints"] else None,
            "length": wall["length"],
            "thickness": wall["thickness"],
            "height": wall["height"],
            "openingArea": wall["openingsArea"],
            "storey": wall["levelName"],
        } for wall in walls[:5]],
        "openings": openings,
        "junctionCandidates": junction_nodes,
        "warnings": ["Opening geometry could not be assigned: " + ", ".join(unassigned_openings)] if unassigned_openings else [],
        "stageTotals": {"walls": len(walls), "openingArea": sum(wall["openingsArea"] or 0 for wall in walls), "junctions": len(junction_nodes), "stagingRows": len(rows)},
    }
    audit = [
        f"DXF INSUNITS {int(raw_unit)} normalized with scale {factor:g} to metres.",
        f"Layer map: walls={wall_patterns}, doors={door_patterns}, windows={window_patterns}.",
        f"Detected {len(openings)} 2D opening elements and {len(junction_nodes)} geometric junction nodes.",
        "Wall thickness is measured only from paired parallel wall boundaries; missing height or thickness is not assumed unless project settings allow it.",
    ]
    if unassigned_openings:
        audit.append(f"Extraction incomplete: {len(unassigned_openings)} opening elements could not be assigned to a wall.")
    if walls and not junction_nodes:
        audit.append("No physical junctions were resolved; review the model geometry and junction candidates.")
    return rows, audit, debug_report


def summarize_extraction(rows, debug_report):
    counts = debug_report.get("counts", {})
    junction_counts = defaultdict(int)
    for row in rows:
        for item in row.get("junctionBreakdown", []):
            junction_counts[item["type"]] += int(safe_float(item.get("count")))
    if not junction_counts:
        for row in rows:
            junction_counts[row.get("junctionType", "Other")] += int(safe_float(row.get("junctionCount")))
    walls_found = int(safe_float(counts.get("walls"), sum(int(safe_float(row.get("wallCount"))) for row in rows)))
    thickness_values = [optional_float(row.get("thickness")) for row in rows]
    thickness_values = [value for value in thickness_values if value is not None and valid_thickness(value)]
    height_values = [optional_float(row.get("height")) for row in rows]
    height_values = [value for value in height_values if value is not None and valid_height(value)]
    openings_complete = all(row.get("openingsComplete", row.get("openingsArea") is not None) for row in rows)
    opening_area = sum(safe_float(row.get("openingsArea")) for row in rows) if openings_complete else None
    door_count = int(safe_float(counts.get("doors")))
    window_count = int(safe_float(counts.get("windows")))
    junction_total = sum(junction_counts.values())
    warnings = list(debug_report.get("warnings", []))
    opening_inventory_present = counts.get("openingInventoryPresent", True)
    if not door_count and not window_count and opening_inventory_present:
        no_opening_message = "No doors or windows found in this model."
    elif not door_count and not window_count:
        no_opening_message = "Opening inventory not found in file."
    else:
        no_opening_message = ""
    if walls_found and not junction_total:
        warnings.append("Model contains walls but no junctions were resolved.")
    if not openings_complete:
        warnings.append(
            "One or more opening areas could not be calculated from file geometry."
            if opening_inventory_present
            else "Opening inventory not found in file."
        )
    if walls_found == 0:
        warnings.append("No wall elements were extracted from the uploaded file.")
    missing_dimensions = any(
        row.get("thickness") is None or row.get("height") is None or row.get("length") is None
        for row in rows
    )
    if missing_dimensions:
        warnings.append("One or more wall dimensions were not found in file geometry.")
    return {
        "wallsFound": walls_found,
        "storeys": sorted({row.get("levelName", "Unassigned level") for row in rows}),
        "doorsFound": door_count,
        "windowsFound": window_count,
        "totalOpeningArea": opening_area,
        "junctionsByType": dict(junction_counts),
        "junctionCount": junction_total,
        "longWalls": sum(int(safe_float(row.get("wallCount"))) for row in rows if row.get("wallClass") == "LONG"),
        "shortWalls": sum(int(safe_float(row.get("wallCount"))) for row in rows if row.get("wallClass") == "SHORT"),
        "thicknessRange": [min(thickness_values), max(thickness_values)] if thickness_values else None,
        "heightRange": [min(height_values), max(height_values)] if height_values else None,
        "unitsDetected": debug_report.get("units", "Not found in file"),
        "extractionIncomplete": bool(warnings),
        "warnings": sorted(set(warnings)),
        "noOpeningsMessage": no_opening_message,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file")
    parser.add_argument("project_id")
    parser.add_argument("batch_id")
    parser.add_argument("options_json")
    parser.add_argument("mode", nargs="?", default="import")
    args = parser.parse_args()
    path = Path(args.file)
    options = json.loads(args.options_json or "{}")
    ext = path.suffix.lower()
    if args.mode == "resolve":
        rows = resolve_staging_json(path, args.project_id, args.batch_id, options)
        print(json.dumps({"rows": rows, "audit": ["Junctions re-resolved by storey using saved centreline geometry."], "sourceFile": path.name, "batchId": args.batch_id}))
        return
    if ext in (".rvt", ".pln", ".dwg"):
        emit_error({".rvt": "RVT is not parsed natively. Export IFC or the documented wall JSON schema with the Revit-side script.", ".pln": "PLN is not parsed natively. Export IFC or JSON through the Archicad Python/JSON API.", ".dwg": "DWG is not parsed natively. Convert it to DXF with ODA/APS, then upload the DXF."}[ext])
    source_file = path.name
    debug_report = {}
    if ext == ".ifc":
        rows, audit, debug_report = ifc_walls(path, args.project_id, source_file, args.batch_id, options)
    elif ext == ".dxf":
        rows, audit, debug_report = dxf_walls(path, args.project_id, source_file, args.batch_id, options)
    elif ext == ".json":
        json_debug = {}
        rows = normalized_json(path, args.project_id, source_file, args.batch_id, options, json_debug)
        try:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
        except Exception as exc:
            emit_error(f"Could not read converted BIM JSON report data: {exc}")
        debug_report = {
            "format": "JSON",
            "units": data.get("units", data.get("lengthUnit", "Not found in file")),
            "scaleToMetres": None,
            "counts": {
                "walls": len(data.get("walls", [])),
                "doors": len(data.get("doors", [])),
                "windows": len(data.get("windows", [])),
                "openings": len(data.get("openings", [])),
                "unassignedOpenings": len(json_debug.get("unassignedOpenings", [])),
                "openingInventoryPresent": any(key in data for key in ("openings", "doors", "windows"))
                or bool(data.get("walls")) and all(
                    "openingsArea" in wall or "openingArea" in wall
                    for wall in data.get("walls", []) if isinstance(wall, dict)
                ),
            },
            "sampleWalls": [{
                "wallRef": row.get("wallRef", row.get("id")),
                "start": (row.get("centerlinePoints") or [None])[0],
                "end": (row.get("centerlinePoints") or [None])[-1],
                "thickness": row.get("thickness"),
                "height": row.get("height"),
                "openingArea": row.get("openingsArea"),
                "storey": row.get("levelName"),
            } for row in data.get("walls", [])[:5]],
            "junctionCandidates": [],
            "openings": json_debug.get("openings", []),
            "warnings": [
                "Opening elements could not be assigned: " + ", ".join(json_debug["unassignedOpenings"])
            ] if json_debug.get("unassignedOpenings") else [],
            "stageTotals": {
                "walls": len(data.get("walls", [])),
                "stagingRows": len(rows),
                "openingArea": sum(safe_float(row.get("openingsArea")) for row in rows) if all(row.get("openingsComplete", True) for row in rows) else None,
            },
        }
        audit = ["Converted BIM JSON normalized using only values present in the file.", f"Wall classification rule: {options.get('classification', 'major-axis')}.", "Missing dimensions are left unfilled unless Allow assumed values is enabled."]
    else:
        emit_error("Supported uploads: IFC, DXF, or normalized BIM JSON. RVT, PLN and DWG require an authoring-tool export first.")
    junction_counts = defaultdict(int)
    for row in rows:
        for item in row.get("junctionBreakdown", []):
            junction_counts[item["type"]] += int(safe_float(item.get("count")))
    extraction_summary = summarize_extraction(rows, debug_report)
    debug_report["stageTotals"] = {
        **debug_report.get("stageTotals", {}),
        "groupedRows": len(rows),
        "wallInstances": extraction_summary["wallsFound"],
        "junctions": extraction_summary["junctionCount"],
        "openingArea": extraction_summary["totalOpeningArea"],
    }
    counts = debug_report.get("counts", {})
    opening_records = debug_report.get("openings", [])
    assigned_openings = sum(
        bool(item.get("host") or item.get("assigned") or item.get("hostWallId") or item.get("hostWallRef"))
        for item in opening_records if isinstance(item, dict)
    )
    opening_total = sum(int(safe_float(counts.get(key))) for key in ("doors", "windows", "openings"))
    debug_report["stages"] = {
        "extract": {
            "wallInstances": extraction_summary["wallsFound"],
            "doors": extraction_summary["doorsFound"],
            "windows": extraction_summary["windowsFound"],
            "openingElements": opening_total,
        },
        "assign": {
            "assignedOpeningElements": assigned_openings,
            "unassignedOpeningElements": counts.get("unassignedOpenings"),
            "openingAreaM2": extraction_summary["totalOpeningArea"],
        },
        "group": {
            "wallInstances": extraction_summary["wallsFound"],
            "junctions": extraction_summary["junctionCount"],
            "rows": len(rows),
        },
        "stage": {
            "wallInstances": extraction_summary["wallsFound"],
            "junctions": extraction_summary["junctionCount"],
            "rows": len(rows),
            "openingAreaM2": extraction_summary["totalOpeningArea"],
        },
        "engine": None,
    }
    print(json.dumps({
        "rows": rows,
        "audit": audit,
        "sourceFile": source_file,
        "batchId": args.batch_id,
        "junctionCounts": dict(junction_counts),
        "extractionSummary": extraction_summary,
        "debugReport": debug_report,
    }))


if __name__ == "__main__":
    main()
