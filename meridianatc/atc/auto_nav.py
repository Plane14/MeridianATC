"""Where the aeroplane should be pointing, as pure geometry.

No simulator, no session, no events: given a position and a route, these
functions say where to go next. The taxi follower and the approach work
in :mod:`meridianatc.atc.autonomous` are the callers; keeping the math here
means it can be checked without a flight.

Three problems, three functions:

* :func:`path_steering` -- follow a polyline of (latitude, longitude)
  points, which is what ``session.taxi_path`` already is: the route the
  tower planned on the airport's own graph. It answers the heading to
  fly, how far off the line the aeroplane is, and how much path is left.

* :func:`runway_end` -- which end of a runway a departure lines up at
  and an arrival touches down on, with the runway's own heading.

* :func:`glide` -- where a three-degree path is, that far from the
  threshold, and how far the aeroplane is above or below it.
"""

from __future__ import annotations

import math

from ..navdata.build import bearing_deg, haversine_nm
from ..navdata.build import project as project
from ..navdata.db import normalize_runway

# How far ahead along the path the taxi steers: far enough to smooth the
# graph's own corners, near enough that a junction is not cut.
TAXI_LOOKAHEAD_M = 120.0
# Within this of a path point the aeroplane counts as having reached it,
# and the follower moves on. A junction's width, roughly.
PATH_REACHED_M = 25.0
# Below this groundspeed the aeroplane is stopped, and a path that will
# not advance is a problem to report rather than to steer around.
STOPPED_KT = 1.0
# How close to a path vertex the aeroplane must be before the committed
# leg may advance onto the next one. Generous enough to catch the fix
# while turning onto it, tight enough that a procedure turn's outbound
# and inbound legs -- tens of miles apart at the ends -- are never
# confused for one another.
PROGRESS_VERTEX_M = 3000.0
# A turn through at least this angle at a path vertex is a reversal -- the
# path doubling back on itself, the way a procedure turn or a hold does.
# There the lookahead may not run on: anticipating past the vertex aims
# the aeroplane back across ground it has just covered, which is the weave
# it then orbits the fix in. Ordinary course changes are well under it.
PATH_REVERSAL_DEG = 120.0


def _path_reverses_at(path, vertex: int) -> bool:
    """Whether the path doubles back on itself at ``path[vertex]``.

    The angle turned through there -- inbound leg against outbound -- near
    a straight about-face marks a reversal. A degenerate leg either side,
    where the bearing is meaningless, is not one: there is no course to
    reverse away from.
    """
    if not (1 <= vertex <= len(path) - 2):
        return False
    a, b, c = path[vertex - 1], path[vertex], path[vertex + 1]
    if haversine_nm(a[0], a[1], b[0], b[1]) < 0.05 \
            or haversine_nm(b[0], b[1], c[0], c[1]) < 0.05:
        return False
    inbound = bearing_deg(a[0], a[1], b[0], b[1])
    outbound = bearing_deg(b[0], b[1], c[0], c[1])
    turn = abs((outbound - inbound + 180.0) % 360.0 - 180.0)
    return turn >= PATH_REVERSAL_DEG


class SteeringPath(list):
    """A polyline plus vertices that may not be turn-anticipated.

    ``barriers`` are point indices the follower must actually reach before
    the lookahead may continue onto the next segment -- ARINC fly-over
    fixes. Ordinary fly-by vertices are absent, so the lookahead keeps its
    normal anticipation there.

    ``progress`` is the segment the aeroplane is committed to. It starts
    unset and latches to the first nearest pick, then only ever moves
    forward: a path that doubles back on itself (a hold, a procedure
    turn) lays an outbound and an inbound leg on the same ground, where
    the nearest pick is decided by float noise and flaps between
    reciprocal headings. Without the latch the aeroplane weaves between
    them and orbits the fix.
    """

    def __init__(self, iterable=(), barriers=()):
        super().__init__(iterable)
        self.barriers = set(barriers)
        self.progress = None


def _point_segment_distance(lat: float, lon: float,
                            a: tuple[float, float],
                            b: tuple[float, float]) -> tuple[float, float]:
    """(metres along the segment, metres off it) for the closest point."""
    # Equirectangular metres: fine at the tens-of-metres scale a taxi leg
    # is, and the same approximation the ground layout uses.
    m_per_deg_lat = 111320.0
    m_per_deg_lon = 111320.0 * math.cos(math.radians((a[0] + b[0]) / 2.0))
    ax, az = 0.0, 0.0
    bx = ((b[1] - a[1] + 180.0) % 360.0 - 180.0) * m_per_deg_lon
    bz = (b[0] - a[0]) * m_per_deg_lat
    px = ((lon - a[1] + 180.0) % 360.0 - 180.0) * m_per_deg_lon
    pz = (lat - a[0]) * m_per_deg_lat
    dx, dz = bx - ax, bz - az
    length2 = dx * dx + dz * dz
    t = 0.0 if length2 == 0 else max(
        0.0, min(1.0, ((px - ax) * dx + (pz - az) * dz) / length2))
    cx, cz = ax + t * dx, az + t * dz
    along = math.hypot(cx - ax, cz - az)
    across = math.hypot(px - cx, pz - cz)
    # Which side: positive to the right of the direction of travel.
    cross = dz * (px - ax) - dx * (pz - az)
    side = across if cross >= 0 else -across
    return along, side


def _nearest_on_path(lat: float, lon: float,
                     path: list[tuple[float, float]],
                     skip_penalty_m: float = 0.0):
    """The leg of ``path`` the aeroplane is closest to.

    Returns ``(index, along_m, side_m, seg_len_m)`` -- the segment
    index, metres along it, the signed cross-track (positive right of
    it) and its length. ``skip_penalty_m`` is the hysteresis a later
    segment must clear to take the pick from an earlier one, per
    segment skipped: where the route doubles back past the aeroplane
    the nearer-by-metres later leg no longer wins on its proximity
    alone, which is the teleport the pursuit target used to take
    between an apron's parallel lanes.
    """
    best = None
    for i, (a, b) in enumerate(zip(path, path[1:], strict=False)):
        along, side = _point_segment_distance(lat, lon, a, b)
        # Distance to the segment itself, for picking the nearest one.
        seg_len_m = haversine_nm(a[0], a[1], b[0], b[1]) * 1852.0
        score = abs(side) + skip_penalty_m * i
        if best is None or score < best[0]:
            best = (score, i, along, side, seg_len_m)
    return None if best is None else best[1:]


def path_steering(lat: float, lon: float, path: list[tuple[float, float]],
                  lookahead_m: float = TAXI_LOOKAHEAD_M,
                  skip_penalty_m: float = 0.0) -> dict | None:
    """Where on a path the aeroplane is, and where to point next.

    ``path`` is a list of (latitude, longitude) -- ``session.taxi_path``.
    The answer is a dict with ``heading`` (degrees true to fly),
    ``cross_track_m`` (signed, positive right of the path), ``remaining_m``
    (path left to the end), ``nearest`` (index of the path point the
    aeroplane is closest to) and ``done`` (the end is reached or the path
    is empty).

    The aeroplane steers at a point ``lookahead_m`` further along the
    path, which is what keeps it on the line through corners instead of
    aiming at the next vertex and overshooting every junction.
    """
    if not path:
        return {"heading": None, "cross_track_m": 0.0, "remaining_m": 0.0,
                "nearest": 0, "done": True}
    if len(path) == 1:
        return {"heading": bearing_deg(lat, lon, path[0][0], path[0][1]),
                "cross_track_m": 0.0,
                "remaining_m": haversine_nm(lat, lon,
                                            path[0][0], path[0][1]) * 1852.0,
                "nearest": 0, "done": haversine_nm(lat, lon, *path[0]) * 1852.0 < PATH_REACHED_M * 2}

    # The segment the aeroplane is closest to, and how far along it.
    found = _nearest_on_path(lat, lon, path, skip_penalty_m)
    if found is None:
        return {"heading": None, "cross_track_m": 0.0, "remaining_m": 0.0,
                "nearest": 0, "done": True}
    index, along_m, side_m, seg_len_m = found
    barriers = set(getattr(path, "barriers", ()) or ())

    # A path that doubles back on itself -- a hold, a procedure turn --
    # lays an outbound and an inbound leg on the same ground, where the
    # nearest pick is decided by sub-millimetre float noise and flaps
    # between reciprocal headings. That is the weave an aeroplane falls
    # into and orbits the fix in. Progress is monotonic instead: the
    # committed leg is kept until the aeroplane reaches the vertex that
    # ends it, a later leg is only taken once its own start vertex is
    # reached, and an earlier one is never revisited. Plain lists (the
    # taxi's sliced route) carry no latch and steer as they always have.
    if isinstance(path, SteeringPath):
        prog = path.progress
        if prog is None:
            prog = index
        else:
            while (prog + 1 <= len(path) - 2
                   and haversine_nm(lat, lon, path[prog + 1][0],
                                    path[prog + 1][1]) * 1852.0
                   <= PROGRESS_VERTEX_M):
                prog += 1
            if index > prog and haversine_nm(
                    lat, lon, path[index][0], path[index][1]) * 1852.0 \
                    <= PROGRESS_VERTEX_M and all(
                        haversine_nm(lat, lon, path[k][0], path[k][1]) * 1852.0
                        <= PROGRESS_VERTEX_M for k in range(prog + 1, index)):
                prog = index
            end_seg = len(path) - 2
            if prog < end_seg and haversine_nm(
                    lat, lon, path[-1][0], path[-1][1]) * 1852.0 \
                    <= PROGRESS_VERTEX_M and all(
                        haversine_nm(lat, lon, path[k][0], path[k][1]) * 1852.0
                        <= PROGRESS_VERTEX_M for k in range(prog + 1, end_seg + 1)):
                prog = end_seg
            prog = min(prog, end_seg)
        path.progress = prog
        if index != prog:
            index = prog
            along_m, side_m = _point_segment_distance(
                lat, lon, path[index], path[index + 1])
            seg_len_m = haversine_nm(
                path[index][0], path[index][1],
                path[index + 1][0], path[index + 1][1]) * 1852.0

    # If the nearest pick has already jumped onto the segment after a
    # fly-over vertex while the aeroplane is still geometrically short of
    # it, steer back to the vertex. Once progress along the outgoing
    # segment exists, the fix has genuinely been overflown.
    if index in barriers and along_m < PATH_REACHED_M * 2.0:
        target = path[index]
        frac = min(1.0, along_m / max(seg_len_m, 1e-6))
        remaining = seg_len_m * (1.0 - frac)
        for j in range(index + 1, len(path) - 1):
            remaining += haversine_nm(path[j][0], path[j][1],
                                      path[j + 1][0], path[j + 1][1]) * 1852.0
        return {"heading": bearing_deg(lat, lon, target[0], target[1]),
                "cross_track_m": side_m,
                "remaining_m": remaining,
                "nearest": index,
                "done": False}

    # Walk forward from the closest point until the lookahead is reached.
    target = None
    walked = lookahead_m
    i = index
    frac_along = min(1.0, along_m / max(seg_len_m, 1e-6))
    while i < len(path) - 1:
        a, b = path[i], path[i + 1]
        seg_m = haversine_nm(a[0], a[1], b[0], b[1]) * 1852.0
        # Where on this segment the walk starts: the projection point on
        # the first segment, the start point on every later one.
        start_frac = frac_along if i == index else 0.0
        available = seg_m * (1.0 - start_frac)
        if walked <= available and seg_m > 0:
            t = start_frac + (walked / seg_m)
            t = min(1.0, t)
            delta_lon = (b[1] - a[1] + 180.0) % 360.0 - 180.0
            target = (a[0] + (b[0] - a[0]) * t,
                      (a[1] + delta_lon * t + 180.0) % 360.0 - 180.0)
            break
        if i + 1 in barriers or _path_reverses_at(path, i + 1):
            # A fly-over fix -- or a vertex the path doubles back at --
            # is a hard gate: anticipation stops exactly at it instead of
            # rounding the corner before the aircraft has passed overhead,
            # or aiming back across ground already covered.
            target = b
            break
        walked -= available
        i += 1
    if target is None:
        target = path[-1]

    # How much path is left: the rest of this segment, then every segment
    # after it.
    remaining = seg_len_m * (1.0 - frac_along)
    for j in range(index + 1, len(path) - 1):
        remaining += haversine_nm(path[j][0], path[j][1],
                                   path[j + 1][0], path[j + 1][1]) * 1852.0
    done = (index >= len(path) - 2
            and haversine_nm(lat, lon, path[-1][0], path[-1][1]) * 1852.0
            < PATH_REACHED_M * 2)

    return {"heading": bearing_deg(lat, lon, target[0], target[1]),
            "cross_track_m": side_m,
            "remaining_m": remaining,
            "nearest": index,
            "done": done}


TURN_AMBIGUOUS_DEG = 179.5


def turn_is_ambiguous(deg: float) -> bool:
    """Whether a turns_ahead corner is a near-exact reversal whose side
    cannot be told from the angle alone."""
    return abs(abs(float(deg or 0.0)) - 180.0) <= 180.0 - TURN_AMBIGUOUS_DEG


def _cross_track_vec(a, b, c) -> float:
    """Sign of the turn a->b->c in local east/north metres (+ = left)."""
    lat0 = float(b[0])
    coslat = math.cos(math.radians(lat0))
    v1x = ((float(b[1]) - float(a[1]) + 180.0) % 360.0 - 180.0) * coslat
    v1z = float(b[0]) - float(a[0])
    v2x = ((float(c[1]) - float(b[1]) + 180.0) % 360.0 - 180.0) * coslat
    v2z = float(c[0]) - float(b[0])
    return v1x * v2z - v1z * v2x


def _path_winding(path) -> float:
    """Coarse signed winding of a whole path (+ = left/anticlockwise)."""
    total = 0.0
    for j in range(1, len(path) - 1):
        total += _cross_track_vec(path[j - 1], path[j], path[j + 1])
    return total


def _signed_turn_deg(path, j: int, leg_in: float, leg_out: float,
                     raw: float) -> float:
    """Signed turn at vertex ``j``, resolving near-180 corners by geometry.

    The shortest-angle modulo folds an exact 180-degree reversal onto
    -180 regardless of which way the hairpin actually turns. Where the
    vertex geometry (or the route's own winding) carries a side, use it
    so right- and left-hand reversals are not one-sided; a perfectly
    straight out-and-back remains ambiguous and is reported at -180.
    """
    if abs(raw) < TURN_AMBIGUOUS_DEG:
        return raw
    if 1 <= j < len(path) - 1:
        cross = _cross_track_vec(path[j - 1], path[j], path[j + 1])
        if abs(cross) > 1e-15:
            # Right turn (positive degrees) is clockwise: negative cross.
            return 180.0 if cross < 0.0 else -180.0
    winding = _path_winding(path)
    if abs(winding) > 1e-15:
        return 180.0 if winding < 0.0 else -180.0
    return raw


def turns_ahead(lat: float, lon: float, path: list[tuple[float, float]],
                window_m: float,
                skip_penalty_m: float = 0.0) -> list[tuple[float, float]]:
    """The corners a path turns at within ``window_m``, nearest first.

    Each entry is ``(metres_ahead, degrees)`` -- how far along the path
    the vertex is, and the signed direction change there (+ = right).
    The corner the speed law wants is each vertex's own change: a U
    built of two right angles is arrived at slowed for the first, so
    the second needs no bigger ask. The projection the distances are
    measured from is the same pick ``path_steering`` makes, hysteresis
    included. A near-exact 180-degree corner preserves its side from
    the local cross-product or route winding; only a perfectly straight
    reversal stays ambiguous (see :func:`turn_is_ambiguous`).
    """
    if len(path) < 3:
        return []
    found = _nearest_on_path(lat, lon, path, skip_penalty_m)
    if found is None:
        return []
    index, along_m, seg_len_m = found[0], found[1], found[3]
    leg_in = bearing_deg(path[index][0], path[index][1],
                         path[index + 1][0], path[index + 1][1])
    ahead_m = seg_len_m - along_m
    out = []
    for j in range(index + 1, len(path) - 1):
        if ahead_m > window_m:
            break
        seg_m = haversine_nm(path[j][0], path[j][1],
                             path[j + 1][0], path[j + 1][1]) * 1852.0
        leg_out = leg_in
        if seg_m >= 0.5:
            leg_out = bearing_deg(path[j][0], path[j][1],
                                  path[j + 1][0], path[j + 1][1])
        raw = (leg_out - leg_in + 540.0) % 360.0 - 180.0
        deg = _signed_turn_deg(path, j, leg_in, leg_out, raw)
        if abs(deg) >= 1.0:
            out.append((ahead_m, deg))
        ahead_m += seg_m
        leg_in = leg_out
    return out


def traffic_ahead(lat: float, lon: float, path: list[tuple[float, float]],
                  contacts, corridor_m: float = 30.0,
                  look_m: float = 150.0) -> list:
    """The aeroplanes the rest of a taxi route is about to reach.

    ``path`` is a lat/lon polyline like ``session.taxi_path``; ``contacts``
    anything with ``latitude``, ``longitude`` and ``on_ground`` (the
    controller's ``Contact`` is that shape). A contact counts when it is on
    the ground, within ``corridor_m`` of the line and within ``look_m``
    along it ahead of the aircraft. The answer is ``(contact, along_m)``
    pairs, nearest first -- for the FO's give-way and the controller's
    "give way to the ..." call, both of which want the first thing met,
    not every thing heard.
    """
    if len(path) < 2 or not contacts:
        return []
    # The aircraft's own spot on the line: the segment it is closest to
    # and how far along it, exactly as path_steering picks it.
    best = None
    for i, (a, b) in enumerate(zip(path, path[1:], strict=False)):
        along, side = _point_segment_distance(lat, lon, a, b)
        off = abs(side)
        if best is None or off < best[0]:
            best = (off, i, along)
    if best is None:
        return []
    _, first_seg, first_along = best

    found = []
    for contact in contacts:
        if not getattr(contact, "on_ground", False):
            continue
        clat = getattr(contact, "latitude", None)
        clon = getattr(contact, "longitude", None)
        if clat is None or clon is None:
            continue
        # Walk the path from the aircraft's spot forward, projecting the
        # contact on each segment: ``covered`` is the distance along the
        # line from the aircraft to the segment's start -- negative on
        # the first segment, where the aircraft sits ``first_along`` in.
        covered = -first_along
        best_hit = None
        for i in range(first_seg, len(path) - 1):
            a, b = path[i], path[i + 1]
            seg_m = haversine_nm(a[0], a[1], b[0], b[1]) * 1852.0
            along, side = _point_segment_distance(clat, clon, a, b)
            ahead_m = covered + min(max(along, 0.0), seg_m)
            if abs(side) <= corridor_m and ahead_m >= -5.0:
                hit = (max(ahead_m, 0.0), contact)
                if best_hit is None or hit[0] < best_hit[0]:
                    best_hit = hit
            covered += seg_m
            if covered > look_m:
                break
        if best_hit is not None and best_hit[0] <= look_m:
            found.append(best_hit)
    found.sort(key=lambda pair: pair[0])
    return [(contact, along) for along, contact in found]


def runway_end(runways, runway: str,
               reference_lat: float | None = None,
               reference_lon: float | None = None):
    """The threshold and heading for a runway designation.

    ``runways`` are the navdb's :class:`Runway` rows; ``runway`` the
    spoken designation ("24", "24L"). Returns ``(lat, lon, heading_deg,
    length_ft, width_ft)`` for the end the designation names -- the
    threshold a departure lines up at and an arrival crosses first --
    or None when the field does not have it.

    Some light-airport runway rows carry only designator, heading and
    length. Those still describe a real strip, and at a CTAF/AFIS field
    they are often the only runway data there is. When the airport's
    reference point is supplied, the threshold is therefore estimated
    from it as a last resort -- never preferred over surveyed endpoint
    coordinates, but better than an aeroplane frozen for want of the
    only runway the field publishes.
    """
    wanted = normalize_runway(runway or "")
    if not wanted:
        return None
    candidates = []
    fallback = []
    for rw in runways:
        coords = (getattr(rw, "le_lat", None), getattr(rw, "le_lon", None),
                  getattr(rw, "he_lat", None), getattr(rw, "he_lon", None))
        le, he = (normalize_runway(getattr(rw, "le_ident", "") or ""),
                  normalize_runway(getattr(rw, "he_ident", "") or ""))
        length = float(getattr(rw, "length_ft", 0.0) or 0.0)
        width = float(getattr(rw, "width_ft", 0.0) or 0.0)
        le_heading = getattr(rw, "le_heading", None)
        he_heading = getattr(rw, "he_heading", None)
        if le_heading is None and he_heading is not None:
            le_heading = (float(he_heading) + 180.0) % 360.0
        if he_heading is None and le_heading is not None:
            he_heading = (float(le_heading) + 180.0) % 360.0
        def designator_heading(ident):
            try:
                number = int(str(ident or "")[:2])
            except ValueError:
                return None
            if not 1 <= number <= 36:
                return None
            return float(number * 10 % 360)
        if le_heading is None:
            le_heading = designator_heading(le)
        if he_heading is None:
            he_heading = designator_heading(he)
        if None not in coords:
            # Which end is the named threshold: the end whose own designation
            # matches first, the magnetic heading as the check after it.
            for ident, lat, lon, other_lat, other_lon in (
                    (le, coords[0], coords[1], coords[2], coords[3]),
                    (he, coords[2], coords[3], coords[0], coords[1])):
                heading = bearing_deg(lat, lon, other_lat, other_lon)
                candidates.append((ident == wanted, ident, lat, lon,
                                   heading, length, width))
            continue
        if length <= 0.0 or reference_lat is None or reference_lon is None:
            continue
        length_nm = length / 6076.12
        for ident, heading, end_lat, end_lon, other_lat, other_lon in (
                (le, le_heading, coords[0], coords[1], coords[2], coords[3]),
                (he, he_heading, coords[2], coords[3], coords[0], coords[1])):
            if ident != wanted or heading is None:
                continue
            heading = float(heading) % 360.0
            if end_lat is not None and end_lon is not None:
                lat, lon = end_lat, end_lon
            elif other_lat is not None and other_lon is not None:
                # One surveyed end plus the published length/heading fixes
                # the other end far better than the airport reference does.
                # The low end lies back along the low-end course; the high
                # end lies forward along it.
                from_other = ((heading + 180.0) if ident == le
                              else float(le_heading)) % 360.0
                lat, lon = project(other_lat, other_lon,
                                   from_other, length_nm)
            else:
                # The reference point is the only centre the row can have:
                # the threshold is half the strip back along its reciprocal.
                lat, lon = project(reference_lat, reference_lon,
                                   (heading + 180.0) % 360.0, length_nm / 2.0)
            fallback.append((lat, lon, heading, length, width))
    exact = [c for c in candidates if c[0]]
    if exact:
        _, _, lat, lon, heading, length, width = exact[0]
        return lat, lon, heading, length, width
    return fallback[0] if fallback else None


def glide(threshold_lat: float, threshold_lon: float,
          threshold_elev_ft: float, distance_nm: float,
          ft_per_nm: float = 318.0, tch_ft: float = 50.0) -> float:
    """Where a three-degree path is, that far from the threshold.

    ``tch_ft`` is the threshold crossing height the path is hung on:
    the glide aims at the touchdown point, about a thousand feet down
    the strip, so it crosses the fence fifty feet up -- not at the
    threshold's own elevation.
    """
    return threshold_elev_ft + tch_ft + max(0.0, distance_nm) * ft_per_nm


def align(lat: float, lon: float, threshold_lat: float, threshold_lon: float,
          runway_heading: float, lookahead_m: float = 0.0) -> dict:
    """How far the aeroplane is from the extended centreline, in metres,
    and the correction to fly to put it on it. Positive offset is right
    of the runway heading.

    ``lookahead_m`` is how far down the line the intercept is aimed.
    Unset, an aeroplane already down the strip gets the angle to the
    threshold itself -- the final-approach law, which at a kilometre
    down the runway is a degree of correction for a wingspan of offset
    and never actually rejoins the line. On the ground the intercept
    wants a fixed distance ahead, the way a crew picks a spot on the
    pavement, not the far end of the strip."""
    distance = haversine_nm(threshold_lat, threshold_lon, lat, lon)
    track = bearing_deg(threshold_lat, threshold_lon, lat, lon)
    rel = math.radians(track - runway_heading)
    across_nm = distance * math.sin(rel)
    along_nm = distance * math.cos(rel)
    # The heading to the threshold is the runway heading only on the
    # centreline; the correction is the difference. Behind the threshold
    # there is no "on the numbers" to intercept -- but the centreline
    # extends back to it, and a hold-short point off that extension is
    # steered onto it, not held parallel to the runway heading for ever.
    if along_nm <= 0.0 or lookahead_m > 0.0:
        correction = max(-60.0, min(60.0, -math.degrees(
            math.atan2(across_nm * 1852.0, lookahead_m or 120.0))))
    else:
        # Off to the right, the nose comes left: the correction is the
        # negative of the offset's angle.
        correction = -math.degrees(math.atan2(across_nm * 1852.0,
                                              along_nm * 1852.0))
    return {"offset_m": across_nm * 1852.0,
            "along_m": along_nm * 1852.0,
            "correction_deg": (correction + 540.0) % 360.0 - 180.0}


__all__ = ["path_steering", "turns_ahead", "turn_is_ambiguous",
           "TURN_AMBIGUOUS_DEG", "traffic_ahead", "runway_end",
           "glide", "align",
           "TAXI_LOOKAHEAD_M", "PATH_REACHED_M", "STOPPED_KT"]
