"""The pilot's taxi, along the airport's real taxiways.

The controller used to invent it. :func:`meridianatc.atc.controller.taxi_route`
hashes the airport and the runway into two or three letters, and the
hold-short was any runway more than thirty degrees off the assigned one,
whether the route went near it or not. It was the same every time, which is
what a pilot needs from it, and it had nothing to do with the airport diagram,
which is what a pilot checks it against. Meanwhile the AI traffic taxiing past
the window drove the simulator's own taxiways (:mod:`meridianatc.atc.ground`), so
the one aeroplane at the field following an invented route was the pilot's.

This plans the pilot's taxi on that same graph:

* out: from the stand the aeroplane is on (or the nearest taxi node, once it
  has pushed) to the departure runway's holding point, preferring the entry
  at the threshold, exactly as :meth:`GroundLayout.departure` does for the
  traffic;
* in: from wherever the aeroplane has stopped after vacating to a real stand
  nobody is on;
* in both, the taxiways in the order they are used, said the way a controller
  says them, and every runway the route crosses -- the first of which is the
  hold-short.

Runways are found from the published runway geometry, not from the
simulator's runway segments. The simulator names a runway segment by one
end's number in an encoding of its own, and Madeira has taxi nodes on the
runway surface that no runway segment touches (see :mod:`meridianatc.atc.ground`);
a route that crosses a runway's centreline is crossing that runway whatever
the segments are called.

Nothing here talks to the simulator or the engine. The layout is handed in,
and a plan that cannot be made is returned as a reason rather than raised, so
the controller can say why it fell back to the invented route.
"""

from __future__ import annotations

import hashlib
import math
import re
from dataclasses import dataclass, field

from ..navdata.db import normalize_runway
from .ground import INTERSECTION_M, GroundLayout, Stand

# How far outside a stand's own radius the aeroplane's reference point can be
# and still be on that stand. The simulator's position is the aeroplane's
# reference point, not its nose wheel, and on a gate an A320 sits some
# fifteen metres off the stand's point.
ON_STAND_M = 20.0

# How far from the nearest taxi node the aeroplane can be and still be
# taxiing on this layout. Further than that it is on grass, on an apron the
# simulator did not describe, or at another field, and a route from the
# nearest node would start somewhere the pilot cannot see.
ON_LAYOUT_M = 250.0

# A leg shorter than this that is neither the first nor the last is the
# graph's own noise -- the few metres of a crossing taxiway an aeroplane
# passes over at a junction -- and is not said. A real short connector, a
# rapid exit or a link between parallels, is longer than this.
SHORT_LEG_M = 30.0

# The most taxiways said in one instruction. Chosen, not published: neither
# FAA JO 7110.65 3-7-2 nor ICAO Doc 4444 12.3.4 sets a number, but five is
# about what a pilot can write down and read back in one breath. Beyond five
# the clearance is cut, the way a controller gives a long taxi in two: "taxi
# via the first five, hold short of the sixth", and the rest once the
# aeroplane is there (split_route; TaxiPlan.split_at). Dropping the shortest
# middle legs, as was done before, left a route the pilot could not follow.
MAX_TAXIWAYS = 5

# How much longer a way round another aeroplane may be than the ordinary
# route before the ordinary route is given anyway. Chosen: half as far again
# is a different taxiway round a block; more than that is a tour of the
# airport to avoid somebody who will have moved by the time the pilot is
# there.
DETOUR = 1.5

# What a taxiway is called on the radio: a letter or two, perhaps a number,
# perhaps a letter after it (Heathrow's A10E, de Gaulle's D2A), or a word and
# a number (Heathrow's LINK 11). The simulator's name table also has labels
# that are not taxiway designators at all (a scenery author's "PARKING", an
# empty string), and a leg with one of those is treated as unnamed rather
# than spelt out.
_DESIGNATOR = re.compile(r"^(?:[A-Z]{1,3}[0-9]{0,3}[A-Z]?|[A-Z]{3,8} [0-9]{1,3})$")
_PREFIXES = ("TAXIWAY ", "TWY ", "TWY")


# A designator's taxiway and its number: "A6" is taxiway A's sixth link, "N2"
# taxiway N's second, "OUT3" a taxiway called OUT's third, "LINK 11" Link's
# eleventh. The scenery labels each segment, so a route along A crossed "A6",
# "A7" and "A8" -- three names the pilot was given for one taxiway.
_FAMILY = re.compile(r"^([A-Z]+?)\s?([0-9]+[A-Z]?)$")


def family(name: str) -> str:
    """The taxiway a designator belongs to: ``A6`` -> ``A``, ``OUT3`` ->
    ``OUT``, ``LINK 11`` -> ``LINK``; a name with no number is its own."""
    found = _FAMILY.match((name or "").strip().upper())
    return found.group(1) if found else (name or "").strip().upper()


def designator(label: str) -> str:
    """A taxiway's spoken designator, or "" if the label is not one."""
    text = (label or "").strip().upper()
    for prefix in _PREFIXES:
        if text.startswith(prefix) and len(text) > len(prefix):
            text = text[len(prefix):].strip()
            break
    return text if _DESIGNATOR.match(text) else ""


@dataclass(frozen=True)
class RunwayLine:
    """One runway as a centreline in the layout's plane."""

    ends: tuple[str, str]          # normalised idents, low end first
    a: tuple[float, float]
    b: tuple[float, float]
    half_width_m: float

    @property
    def name(self) -> str:
        """The end a hold-short names. The low end, as the published runway
        designation starts with it ("4L/22R"); nothing in the data says
        which way the runway being crossed is in use."""
        return self.ends[0]


@dataclass
class TaxiPlan:
    """A taxi instruction's worth of route."""

    names: list[str]
    nodes: list[object]
    # Every runway the route crosses, in the order it reaches them.
    crossings: list[str]
    # Where it goes: a stand for a taxi in, None for a taxi out.
    stand: Stand | None = None
    # The route as (latitude, longitude), for the map.
    points: list[tuple[float, float]] = field(default_factory=list)
    # Where each name starts, as an index into ``nodes``.
    starts: list[int] = field(default_factory=list)
    # The route cut at MAX_TAXIWAYS (split_route): where the aeroplane is
    # held short, as (latitude, longitude), for the rest to be given there.
    split_at: tuple[float, float] | None = None
    # The second leg GroundLayout.departure computes: from the route's
    # last node -- the holding point -- along the connector onto the
    # runway and a little past it onto the centreline, as (latitude,
    # longitude). Given to the aeroplane only when the tower says line
    # up: steering the straight intercept to the extended centreline
    # instead is the corner across the infield a hold like A3 hangs in
    # front of it. Empty for a taxi in or an invented route.
    lineup: list[tuple[float, float]] = field(default_factory=list)
    # An intersection departure (ground.INTERSECTION_M past the
    # threshold): the taxiway the entry joins the runway at, and the
    # runway still ahead of it in metres. Empty and zero when the plan
    # is to the full length -- the clearance only names the taxiway
    # when the aeroplane is not using it all (JO 7110.65 3-7-1).
    intersection: str = ""
    remaining_m: float = 0.0

    @property
    def hold_short(self) -> str:
        return self.crossings[0] if self.crossings else ""

    @property
    def first(self) -> list[str]:
        return split_route(self.names)[0]

    @property
    def hold_at(self) -> str:
        return split_route(self.names)[1]

    @property
    def rest(self) -> list[str]:
        return split_route(self.names)[2]


def runway_lines(layout: GroundLayout, runways) -> list[RunwayLine]:
    """The published runways, as centrelines in the layout's plane.

    ``runways`` are :class:`meridianatc.navdata.db.Runway` rows, or anything with
    the same idents, end coordinates and width. Runways without coordinates
    for both ends are left out: a crossing found against a guessed centreline
    would be a hold-short short of nothing.
    """
    found = []
    for runway in runways:
        coords = (getattr(runway, "le_lat", None), getattr(runway, "le_lon", None),
                  getattr(runway, "he_lat", None), getattr(runway, "he_lon", None))
        if None in coords or not runway.le_ident or not runway.he_ident:
            continue
        width_m = max(float(getattr(runway, "width_ft", 0.0) or 0.0), 100.0) \
            * 0.3048
        found.append(RunwayLine(
            (normalize_runway(runway.le_ident), normalize_runway(runway.he_ident)),
            layout.to_xy(coords[0], coords[1]),
            layout.to_xy(coords[2], coords[3]),
            width_m / 2.0))
    # Sorted so the same airport gives the same list whatever order the
    # database returned it in.
    found.sort(key=lambda line: line.ends)
    return found


def _point_to_segment(p, a, b) -> float:
    dx, dz = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dz * dz
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx
                                                   + (p[1] - a[1]) * dz) / length))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dz))


def distance_to_line(layout: GroundLayout, line: RunwayLine,
                     latitude: float, longitude: float) -> float:
    """Metres from a position to a runway's centreline, in the layout's
    plane: how far short of the strip the aeroplane is holding, or how far
    onto it."""
    return _point_to_segment(layout.to_xy(latitude, longitude), line.a, line.b)


def _cross(o, a, b) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segment_gap(p, q, a, b) -> float:
    """The closest two segments come; zero where they cross."""
    d1, d2 = _cross(a, b, p), _cross(a, b, q)
    d3, d4 = _cross(p, q, a), _cross(p, q, b)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) \
            and d1 != 0 and d2 != 0 and d3 != 0 and d4 != 0:
        return 0.0
    return min(_point_to_segment(p, a, b), _point_to_segment(q, a, b),
               _point_to_segment(a, p, q), _point_to_segment(b, p, q))


def _crossing_spans(points: list[tuple[float, float]],
                    lines: list[RunwayLine],
                    exclude: set[str] = frozenset()
                    ) -> list[tuple[int, int, str]]:
    """``(enter_idx, exit_idx, runway)`` spans for every strip entered."""
    excluded = {normalize_runway(e) for e in exclude if e}
    spans: list[tuple[int, int, str]] = []
    for line in lines:
        ends = {normalize_runway(e) for e in line.ends if e}
        if excluded & ends:
            continue
        enter: int | None = None
        last_on: int = 0
        for index, (p, q) in enumerate(zip(points, points[1:], strict=False)):
            gap = _segment_gap(p, q, line.a, line.b)
            if enter is None and gap <= line.half_width_m:
                enter = index
                last_on = index + 1
            elif enter is not None:
                if gap <= line.half_width_m + 15.0:
                    last_on = index + 1
                else:
                    spans.append((enter, last_on, line.name))
                    enter = None
        if enter is not None:
            spans.append((enter, last_on, line.name))
    spans.sort()
    return spans


def _crossing_hits(points: list[tuple[float, float]],
                   lines: list[RunwayLine],
                   exclude: set[str] = frozenset()
                   ) -> list[tuple[int, str]]:
    """``(point index, runway)`` for every strip the route enters."""
    return [(enter, name) for enter, _exit, name
            in _crossing_spans(points, lines, exclude)]


def crossings(points: list[tuple[float, float]], lines: list[RunwayLine],
              exclude: set[str] = frozenset()) -> list[str]:
    """Every runway a route goes onto or across, in the order it gets there.

    ``exclude`` are runway idents (either end) the route is allowed on
    without a crossing clearance: the departure runway, which it is going to,
    and the arrival runway, which it is coming off.
    """
    return [name for _, name in _crossing_hits(points, lines, exclude)]


def _node_point_indices(layout: GroundLayout, nodes: list[object],
                        points: list[tuple[float, float]]) -> list[int]:
    """Map each node monotonically to an index in ``points``."""
    mapped: list[int] = []
    cursor = 0
    last = 0
    for node in nodes:
        xy = layout.xy.get(node)
        if xy is not None:
            found = None
            for idx in range(cursor, len(points)):
                if points[idx] == xy:
                    found = idx
                    break
            if found is not None:
                cursor = found
                last = found
        mapped.append(last)
    return mapped


def _route_crossings(layout: GroundLayout, nodes: list[object],
                     points: list[tuple[float, float]],
                     lines: list[RunwayLine],
                     exclude: set[str]) -> list[str]:
    """The runways a route crosses, geometry and apt.dat zones together.

    The centreline test sees the pavement; the scenery's own 1204 active
    zones see the whole runway environment -- the hold-short connectors
    that stop short of the strip, the ILS critical-area links -- which is
    where a crossing clearance is really owed. A zone names runway ends;
    the crossing keeps the strip's low-end ident like the geometric ones,
    and overlapping/adjacent spans of the same runway are merged once at
    the earlier point while genuinely separate crossings remain distinct.
    With no zones published (MSFS, or an apt.dat that marks none) this is
    the geometry alone.
    """
    spans = _crossing_spans(points, lines, exclude)
    zones = getattr(layout, "active_zones", None) or {}
    if zones:
        excluded = {normalize_runway(e) for e in exclude if e}
        end_to_line: dict[str, RunwayLine] = {}
        line_ends: dict[str, set[str]] = {}
        for line in lines:
            norm_ends = {normalize_runway(end) for end in line.ends if end}
            line_ends[line.name] = norm_ends
            for end in norm_ends:
                end_to_line.setdefault(end, line)
        pt_indices = _node_point_indices(layout, nodes, points)
        for index, (a, b) in enumerate(zip(nodes, nodes[1:], strict=False)):
            zone = zones.get(frozenset((a, b)))
            if not zone:
                continue
            start_idx = pt_indices[index]
            end_idx = max(start_idx, pt_indices[index + 1])
            for _kind, runways in zone:
                for rwy in runways:
                    line = end_to_line.get(normalize_runway(rwy))
                    if line is None or (excluded & line_ends[line.name]):
                        continue
                    spans.append((start_idx, end_idx, line.name))
    # Merge overlapping or touching spans for the same runway independently
    # so adjacent zone+pavement hits collapse once while two distinct
    # crossings of the same strip remain two crossings.
    by_runway: dict[str, list[tuple[int, int]]] = {}
    for start_idx, end_idx, name in spans:
        by_runway.setdefault(name, []).append((start_idx, end_idx))
    merged: list[tuple[int, str]] = []
    for name, intervals in by_runway.items():
        intervals.sort()
        cur_start, cur_end = intervals[0]
        for s_idx, e_idx in intervals[1:]:
            if s_idx <= cur_end:
                cur_end = max(cur_end, e_idx)
            else:
                merged.append((cur_start, name))
                cur_start, cur_end = s_idx, e_idx
        merged.append((cur_start, name))
    merged.sort(key=lambda hit: (hit[0], hit[1]))
    return [name for _, name in merged]


@dataclass(frozen=True)
class TaxiwayCrossing:
    """Where a named taxiway's pavement crosses a runway's centreline.

    The published LAHSO table holds aircraft short of taxiways at named
    points; this is the geometry those points are measured from, in the
    layout's own plane so distances to them are metres an aeroplane can
    be steered to.
    """

    taxiway: str
    runway: str                    # the crossing runway's low-end ident
    ends: tuple[str, str]
    x: float
    z: float
    fraction: float                # along the centreline, a-end 0 to b-end 1


def taxiway_crossings(layout: GroundLayout,
                      lines: list[RunwayLine]) -> list[TaxiwayCrossing]:
    """Every place a named taxiway crosses a runway, deduplicated.

    A crossing is a non-runway edge with a taxiway label whose segment
    passes within the runway's half width of the centreline. The same
    taxiway cut into several segments crosses once: the point kept is the
    first found, the edges being metres apart on the same pavement.
    """
    found: list[TaxiwayCrossing] = []
    seen: set[tuple[str, str]] = set()
    for a, neighbours in layout.edges.items():
        for b, _length, runway, label in neighbours:
            if runway or not label:
                continue
            pa, pb = layout.xy.get(a), layout.xy.get(b)
            if pa is None or pb is None:
                continue
            for line in lines:
                gap = _segment_gap(pa, pb, line.a, line.b)
                if gap > line.half_width_m:
                    continue
                label_desig = designator(label)
                if not label_desig:
                    continue
                key = (label_desig, line.ends[0])
                if key in seen:
                    continue
                seen.add(key)
                point, fraction = _intersection(pa, pb, line.a, line.b)
                if point is None:
                    # Parallel overlap: the nearer endpoint stands in.
                    point = pa if _point_to_segment(pa, line.a, line.b)                         < _point_to_segment(pb, line.a, line.b) else pb
                    fraction = _fraction_along(point, line)
                found.append(TaxiwayCrossing(
                    label_desig, line.ends[0], line.ends,
                    point[0], point[1], fraction))
    found.sort(key=lambda hit: (hit.runway, hit.fraction, hit.taxiway))
    return found


def _intersection(p, q, a, b):
    """The crossing point of two segments as ``(x, z), fraction`` along
    the runway segment ``a``-``b``, or (None, 0) where they are parallel."""
    dx1, dz1 = q[0] - p[0], q[1] - p[1]
    dx2, dz2 = b[0] - a[0], b[1] - a[1]
    det = dx1 * dz2 - dz1 * dx2
    if abs(det) < 1e-9:
        return None, 0.0
    # p + t*(q-p) = a + u*(b-a); solve for u, the runway fraction.
    px, pz = a[0] - p[0], a[1] - p[1]
    u = (px * dz1 - pz * dx1) / det
    return (a[0] + u * dx2, a[1] + u * dz2), u


def _fraction_along(point, line) -> float:
    dx, dz = line.b[0] - line.a[0], line.b[1] - line.a[1]
    length = dx * dx + dz * dz
    if not length:
        return 0.0
    return max(0.0, min(1.0, ((point[0] - line.a[0]) * dx
                              + (point[1] - line.a[1]) * dz) / length))


# A crossing aircraft this close to the taxiway's runway crossing is the
# traffic a taxiway LAHSO protects: on the pavement crossing it, or close
# enough to be rolling onto it inside the landing roll's horizon.
CROSSING_TRAFFIC_M = 200.0


def crossing_traffic(layout: GroundLayout, hits: list[TaxiwayCrossing],
                     contacts, within_m: float = CROSSING_TRAFFIC_M) -> list:
    """The aircraft at each taxiway's runway crossing, nearest first.

    Rows are ``(crossing, contact, metres)``. An aeroplane holding short of
    the crossing on the taxiway, rolling over it, or just across and not yet
    clear of the point all count -- the distinction barely matters at taxi
    speed, and the landing aircraft's rollout is the minute being protected.
    """
    found = []
    for hit in hits:
        for contact in contacts:
            if not getattr(contact, "on_ground", True):
                continue
            try:
                x, z = layout.to_xy(float(contact.latitude),
                                    float(contact.longitude))
            except (TypeError, ValueError, AttributeError):
                continue
            metres = math.dist((x, z), (hit.x, hit.z))
            if metres <= within_m:
                found.append((hit, contact, metres))
    found.sort(key=lambda row: row[2])
    return found


def spoken_route(layout: GroundLayout, nodes: list[object], *,
                 inbound: bool = False) -> list[tuple[str, int]]:
    """The taxiways a route uses, the way a controller says them, each with
    the index in ``nodes`` where it starts.

    Each segment is its taxiway (``A6``, ``A7`` -> ``A``) and the same
    taxiway is said once however many segments it is cut into; its number is
    kept only where it names a place -- the holding point at the end of a
    route out, the runway exit at the start of a route in (the pilot's rule,
    30 Oct 2026). Unnamed connectors are not said, the few metres of a
    crossing taxiway passed over at a junction are not said at all, and a
    taxiway rejoined later is said again so the route stays clear.
    """
    legs: list[list] = []          # [family, metres, first name, last name, start]
    for index, (a, b) in enumerate(zip(nodes, nodes[1:], strict=False)):
        for other, length, runway, label in layout.edges.get(a, ()):
            if other != b:
                continue
            name = "" if runway else designator(label)
            if not name:
                break
            kind = family(name)
            if legs and legs[-1][0] == kind:
                legs[-1][1] += length
                legs[-1][3] = name
            else:
                legs.append([kind, length, name, name, index])
            break
    if len(legs) > 2:
        legs = [legs[0]] + [leg for leg in legs[1:-1]
                            if leg[1] >= SHORT_LEG_M] + [legs[-1]]
        # Dropping a short leg can bring the same taxiway together again.
        joined: list[list] = []
        for leg in legs:
            if joined and joined[-1][0] == leg[0]:
                joined[-1][1] += leg[1]
                joined[-1][3] = leg[3]
            else:
                joined.append(leg)
        legs = joined
    out = []
    for i, (kind, _metres, first, last, start) in enumerate(legs):
        if inbound and i == 0:
            said = first                    # the runway exit
        elif not inbound and i == len(legs) - 1:
            said = last                     # the holding point
        else:
            said = kind
        out.append((said, start))
    return out


def spoken_legs(layout: GroundLayout, nodes: list[object], *,
                inbound: bool = False) -> list[str]:
    """The names of :func:`spoken_route`, without where each starts."""
    return [name for name, _ in spoken_route(layout, nodes, inbound=inbound)]


def split_route(names: list[str], cap: int = MAX_TAXIWAYS
                ) -> tuple[list[str], str, list[str]]:
    """``(said now, held short of, said once there)``: the whole route when
    it is ``cap`` taxiways or fewer; else the first ``cap``, the next one to
    hold short of, and the rest from there."""
    names = list(names)
    if len(names) <= cap:
        return names, "", []
    return names[:cap], names[cap], names[cap:]


# The taxiways whose names are words, said as words, per field: the data
# file (data/navdata/taxiway_words.csv: airport, label, word, source), and
# otherwise speech.taxiway's own rule -- three letters or more with a vowel
# in them are a word ("OUT" is "Out", not "Oscar Uniform Tango").
_WORDS: dict[str, dict[str, str]] | None = None


def _words() -> dict[str, dict[str, str]]:
    global _WORDS
    if _WORDS is None:
        import csv

        from ..paths import navdata_dir

        found: dict[str, dict[str, str]] = {}
        try:
            path = navdata_dir() / "taxiway_words.csv"
            with open(path, encoding="utf-8", newline="") as handle:
                rows = [line for line in handle if not line.startswith("#")]
            for row in csv.DictReader(rows):
                ident = (row.get("airport") or "").strip().upper()
                label = (row.get("label") or "").strip().upper()
                word = (row.get("word") or "").strip().upper()
                if ident and label and word:
                    found.setdefault(ident, {})[label] = word
        except OSError:
            pass
        _WORDS = found
    return _WORDS


def say_words(airport: str, names) -> list[str]:
    """``names`` with each taxiway the field calls by a word spelled as
    that word ("OUT3" -> "OUTER 3" at Brussels), for the phrase to read;
    the names themselves -- what the map and the log carry -- are kept."""
    table = _words().get((airport or "").strip().upper(), {})
    out = []
    for name in names:
        found = _FAMILY.match((name or "").strip().upper())
        kind = found.group(1) if found else (name or "").strip().upper()
        word = table.get(kind)
        if word is None:
            out.append(name)
        elif word == "-":
            # Spelled, whatever it looks like: its letters apart, so no
            # rule takes them for a word.
            out.append(" ".join(name.replace(" ", "")))
        elif found:
            out.append(f"{word} {found.group(2)}")
        else:
            out.append(word)
    return out


def stand_under(layout: GroundLayout, x: float, z: float) -> Stand | None:
    """The stand the aeroplane is sitting on, or None.

    Only a stand the route can start from counts, and the nearest wins
    (lowest index on a tie, so it never depends on float noise).
    """
    best: tuple[float, int] | None = None
    found = None
    for stand in layout.stands:
        if ("k", stand.index) not in layout.edges:
            continue
        distance = math.hypot(stand.x - x, stand.z - z)
        if distance > stand.radius + ON_STAND_M:
            continue
        key = (round(distance, 3), stand.index)
        if best is None or key < best:
            best, found = key, stand
    return found


def _on_layout(layout: GroundLayout, x: float, z: float) -> bool:
    node = layout.nearest_node(x, z)
    if node is None:
        return False
    nx, nz = layout.xy[node]
    return math.hypot(nx - x, nz - z) <= ON_LAYOUT_M


def _length(legs) -> float:
    """Metres from the start to the runway, line-up included."""
    return sum(math.dist(p, q) for leg in legs
               for p, q in zip(leg.points, leg.points[1:], strict=False))


def car_ahead(latitude: float, longitude: float,
              path: list[tuple[float, float]], lead_m: float,
              done_m: float = 20.0
              ) -> tuple[float, float, float] | None:
    """Where a follow-me car belongs on ``path`` while the aeroplane taxis.

    The route is a lat/lon polyline (``FlightSession.taxi_path``). The car
    leads the aeroplane by ``lead_m`` along the line, clamped to the line's
    end -- the clearance limit -- and pulls off entirely once the aeroplane
    is within ``done_m`` of it. Returns (lat, lon, heading) for the car, or
    None when the drive is over or the aeroplane is nowhere near the route
    (off-route is TaxiWatch's call, not the car's: it just waits).

    Distances use the same equirectangular metre as :meth:`TaxiWatch` --
    close enough at taxi distances, and free.
    """
    if len(path) < 2:
        return None
    kx = 111320.0 * math.cos(math.radians(latitude))
    ky = 110540.0
    xy = [((lon - longitude) * kx, (lat - latitude) * ky)
          for lat, lon in path]

    # The aeroplane's progress: the length of line already behind the point
    # it is closest to, projected onto its nearest segment.
    progress, total, best_t, best_d = 0.0, 0.0, 0.0, math.inf
    best_seg, best_seg_len = 0, 0.0
    for i, ((ax, ay), (bx, by)) in enumerate(zip(xy, xy[1:], strict=False)):
        dx, dy = bx - ax, by - ay
        seg = math.hypot(dx, dy)
        t = 0.0
        if seg > 0:
            t = max(0.0, min(1.0, -(ax * dx + ay * dy) / (seg * seg)))
        px, py = ax + t * dx, ay + t * dy
        d = math.hypot(px, py)
        if d < best_d:
            best_d, best_seg, best_t, best_seg_len = d, i, t, seg
        total += seg
    for (ax, ay), (bx, by) in zip(xy[:best_seg + 1],
                                  xy[1:best_seg + 1], strict=False):
        progress += math.hypot(bx - ax, by - ay)
    progress += best_t * best_seg_len

    if best_d > 250.0 or total - progress <= done_m:
        return None

    # The car's spot: lead metres further along, on whatever segment holds
    # that distance, aimed down the route.
    want = min(progress + lead_m, total)
    run, last_hdg = 0.0, 0.0
    for (ax, ay), (bx, by) in zip(xy, xy[1:], strict=False):
        seg = math.hypot(bx - ax, by - ay)
        if seg > 0:
            last_hdg = math.degrees(math.atan2(bx - ax, by - ay)) % 360.0
        if run + seg >= want and seg > 0:
            f = (want - run) / seg
            x, z = ax + f * (bx - ax), ay + f * (by - ay)
            lat = latitude + z / ky
            lon = longitude + x / kx if kx else longitude
            return lat, lon, last_hdg
        run += seg
    last = path[-1]
    return last[0], last[1], last_hdg


def _threshold(lines: list[RunwayLine], runway: str):
    """(threshold xy, heading, length) for a runway end, or None."""
    wanted = normalize_runway(runway)
    for line in lines:
        if wanted not in line.ends:
            continue
        start, end = (line.a, line.b) if wanted == line.ends[0] \
            else (line.b, line.a)
        heading = math.degrees(math.atan2(end[0] - start[0],
                                          end[1] - start[1])) % 360.0
        return start, heading, math.dist(start, end)
    return None


def avoid_near(layout: GroundLayout,
               obstacles: list[tuple[float, float, float]]) -> set[object]:
    """Taxi nodes another aeroplane on the ground is sitting on.

    ``obstacles`` are (x, z, radius) in the layout's plane. A route never
    goes through a stand anyway (:meth:`GroundLayout.route`); this is the
    taxiway an AI aeroplane is stopped on.
    """
    found = set()
    for node, (nx, nz) in layout.xy.items():
        if node[0] != "p":
            continue
        if any(math.hypot(nx - x, nz - z) <= radius for x, z, radius in obstacles):
            found.add(node)
    return found


def closed_runway_edges(layout: GroundLayout, lines: list[RunwayLine],
                        *, along=frozenset(), across=frozenset()
                        ) -> set[tuple[object, object]]:
    """Edges a taxi route may not use: the ones running along the runways
    named in ``along``, and the ones crossing the runways in ``across``
    (runway idents, either end).

    A taxi on the pavement of a runway in use is not a taxi route, it is a
    runway incursion with a callsign: where a way round exists the route
    should take it, and where none does the callers' fallback gives the
    runway route a clearance would have had to cover anyway.
    """
    want_along = {normalize_runway(r) for r in along if r}
    want_across = {normalize_runway(r) for r in across if r}
    closed: set[tuple[object, object]] = set()
    for line in lines:
        ends = set(line.ends)
        if not (ends & want_along or ends & want_across):
            continue
        start, end = line.a, line.b
        heading = math.degrees(math.atan2(end[0] - start[0],
                                          end[1] - start[1])) % 360.0
        try:
            a_edges, x_edges = layout.strip_edges(
                start, heading, math.dist(start, end))
        except (AttributeError, TypeError, ValueError):
            continue
        if ends & want_along:
            closed |= a_edges
        if ends & want_across:
            closed |= x_edges
    return closed


def busy_runways(layout: GroundLayout | None, navdb, ident: str,
                 ends, weather=None) -> set[str]:
    """The strips a taxi route should treat as in use.

    ``ends`` are the runways the caller already knows -- the session's
    departure and arrival, the runway it is bound for. To them this adds
    whatever else the field is really working at the same time: the
    scenery's own traffic flow where the layout carries one (X-Plane's
    apt.dat runway-in-use rules), else the nav database's active-runway
    list -- the curated groups and, at an airline field, the chosen
    runway's parallels.
    """
    busy = {normalize_runway(r) for r in ends if r}
    from . import flows as flowmod

    flow = flowmod.pick_flow(getattr(layout, "flows", None), weather) \
        if layout is not None else None
    if flow is not None:
        busy |= {normalize_runway(e)
                 for e in flow.ends(True) + flow.ends(False)}
        return busy
    if navdb is None or not ident:
        return busy
    big = False
    try:
        from . import fleet as fleets

        kind = fleets.classify(navdb, ident)
        big = bool(getattr(kind, "airline", False)
                   or getattr(kind, "scheduled", False))
    except Exception:
        big = False
    for runway in ends:
        if not runway:
            continue
        try:
            for departing in (True, False):
                busy |= {normalize_runway(e) for e in
                         navdb.active_runways(ident, runway, departing,
                                              parallels=big)}
        except (AttributeError, TypeError):
            busy.add(normalize_runway(runway))
    return busy


def plan_departure(layout: GroundLayout, latitude: float, longitude: float,
                   runway: str, lines: list[RunwayLine],
                   avoid: set[object] = frozenset(),
                   busy: set[str] = frozenset(),
                   need_m: float = 0.0,
                   prefer_intersection: bool = False
                   ) -> tuple[TaxiPlan | None, str]:
    """From where the aeroplane is to the holding point of ``runway``.

    Returns the plan and "" or None and why there is none. ``avoid`` (taxi
    nodes another aeroplane is stopped on) is kept clear of where there is a
    reasonable way round (``DETOUR``) and not otherwise: an aeroplane stopped
    on a taxiway now will usually have moved by the time the pilot gets
    there, and no route at all is worse than one through where it was.
    ``busy`` is every runway in use, the departure runway included: the
    route is kept off their pavement where a way round exists -- on it
    only when the runway itself is the way (a backtrack field), and never
    through a different in-use runway it could go around.
    """
    end = _threshold(lines, runway)
    if end is None:
        return None, f"runway {runway} has no published position"
    threshold, heading, length_m = end
    x, z = layout.to_xy(latitude, longitude)
    stand = stand_under(layout, x, z)
    if stand is None and not _on_layout(layout, x, z):
        return None, "the aeroplane is not on the simulator's taxiways"
    own = {normalize_runway(runway)}
    own |= next((set(line.ends) for line in lines if own & set(line.ends)),
                set())
    in_use = own | {normalize_runway(r) for r in busy if r}
    foreign = {normalize_runway(end) for line in lines for end in line.ends
               if normalize_runway(end) not in own}
    no_foreign = in_use | foreign
    closed = closed_runway_edges(
        layout, lines, along=no_foreign, across=in_use - own)
    closed_along = closed_runway_edges(layout, lines, along=no_foreign) \
        if closed else set()
    foreign_along = closed_runway_edges(layout, lines, along=foreign) \
        if closed else set()
    legs = layout.departure(stand, (x, z), threshold, heading, length_m,
                            closed=closed, need_m=need_m,
                            prefer_intersection=prefer_intersection)
    if legs is None and closed_along != closed:
        legs = layout.departure(stand, (x, z), threshold, heading, length_m,
                                closed=closed_along, need_m=need_m,
                                prefer_intersection=prefer_intersection)
    if legs is None and foreign_along != closed_along:
        legs = layout.departure(stand, (x, z), threshold, heading, length_m,
                                closed=foreign_along, need_m=need_m,
                                prefer_intersection=prefer_intersection)
    if avoid and legs is not None:
        around = layout.departure(stand, (x, z), threshold, heading,
                                  length_m, avoid=set(avoid), closed=closed,
                                  need_m=need_m,
                                  prefer_intersection=prefer_intersection)
        if around is None and closed:
            around = layout.departure(stand, (x, z), threshold, heading,
                                      length_m, avoid=set(avoid),
                                      closed=foreign_along, need_m=need_m,
                                      prefer_intersection=prefer_intersection)
        # Round somebody only by a way a controller would give. Avoiding an
        # aeroplane stopped at the entry found a two-kilometre backtrack from
        # the far end of the runway; the ordinary route, with them gone by
        # the time the pilot gets there, is the better instruction.
        if around is not None and _length(around) <= DETOUR * _length(legs):
            legs = around
    if legs is None:
        where = f"stand {stand.number}" if stand is not None else "here"
        return None, f"no taxiway path from {where} to runway {runway}"
    taxi_out = legs[0]
    nodes = [node for node in taxi_out.nodes if node is not None]
    reciprocal = next((line.ends for line in lines
                       if normalize_runway(runway) in line.ends), ())
    plan = _plan(layout, nodes, taxi_out.points, lines,
                 {runway, *reciprocal}, inbound=False)
    # The line-up leg the planner already walked: the holding point's
    # connector onto the runway and the centreline just past the entry,
    # kept for the FO's "line up and wait" so it does not steer the
    # free-space intercept across the grass inside the turn.
    plan.lineup = [layout.to_latlon(*p) for p in legs[1].points]
    # Joining the runway anywhere but the threshold is an intersection
    # departure: the taxiway it commits on is the edge it steps onto the
    # pavement with (the route's last name when that edge is unlabeled),
    # and the pavement still ahead of the line-up is what the pilot is
    # owed to hear about. The distance is the fact and is kept whether
    # or not a name can be given -- the FO lines up where it joined on
    # an unnamed field too; the name is only what the clearance can say.
    along = getattr(legs[1], "entry_along_m", None)
    raw_along = getattr(legs[1], "entry_raw_along_m", along)
    joined_on = getattr(legs[1], "entry_name", "")
    if raw_along is not None and raw_along > INTERSECTION_M:
        plan.intersection = joined_on or (plan.names[-1] if plan.names else "")
        plan.remaining_m = max(0.0, length_m - (along if along is not None else raw_along))
    return plan, ""


def _plan(layout: GroundLayout, nodes, points, lines, exclude, *,
          inbound: bool, stand=None) -> TaxiPlan:
    said = spoken_route(layout, nodes, inbound=inbound)
    names = [name for name, _ in said]
    starts = [start for _, start in said]
    split_at = None
    if len(names) > MAX_TAXIWAYS:
        node = nodes[starts[MAX_TAXIWAYS]]
        split_at = layout.to_latlon(*layout.xy[node])
    return TaxiPlan(
        names=names, nodes=nodes,
        crossings=_route_crossings(layout, nodes, points, lines, exclude),
        stand=stand, points=[layout.to_latlon(*p) for p in points],
        starts=starts, split_at=split_at)


def _stable(*parts: str) -> int:
    return int.from_bytes(
        hashlib.sha256("|".join(parts).encode("utf-8")).digest()[:6], "big")


def _along_runway(line: RunwayLine, runway: str, point) -> float:
    """Metres along the landing direction of ``runway`` for ``point``."""
    a, b = line.a, line.b
    if normalize_runway(runway) == line.ends[-1]:
        a, b = b, a
    dx, dz = b[0] - a[0], b[1] - a[1]
    span = math.hypot(dx, dz)
    if not span:
        return 0.0
    return ((point[0] - a[0]) * dx + (point[1] - a[1]) * dz) / span


def _runway_frame(line: RunwayLine, point) -> tuple[float, float]:
    """Metres along and across ``line``'s pavement frame for ``point``.

    Unlike a point-to-segment distance, the along coordinate keeps counting
    past the threshold. Runway-end connectors and turn pads live there --
    X-Plane's apt.dat marks the holding/turning links as runway-zone edges --
    so they must still be recognised as part of the runway environment.
    """
    dx, dz = line.b[0] - line.a[0], line.b[1] - line.a[1]
    span = math.hypot(dx, dz)
    if not span:
        return 0.0, 0.0
    along = ((point[0] - line.a[0]) * dx
             + (point[1] - line.a[1]) * dz) / span
    across = abs((point[0] - line.a[0]) * dz
                 - (point[1] - line.a[1]) * dx) / span
    return along, across


def _in_runway_environment(line: RunwayLine, point,
                           end_pad_m: float = 60.0,
                           edge_pad_m: float = 15.0) -> bool:
    """Whether ``point`` lies on the strip or its connector/shoulder pads.

    The fifteen-metre edge pad matches the runway-zone classification the
    X-Plane apt.dat reader uses: the link leaving the pavement commonly
    starts on the shoulder, outside the painted edge but still part of the
    runway environment.
    """
    along, across = _runway_frame(line, point)
    span = math.dist(line.a, line.b)
    return -end_pad_m <= along <= span + end_pad_m         and across <= line.half_width_m + edge_pad_m


def _arrival_exits(layout: GroundLayout, lines: list[RunwayLine], runway: str,
                   at) -> list[object]:
    """Ranked taxi nodes a landing rollout can actually leave ``runway`` by.

    Prefers connectors still ahead in the landing direction (nearest first),
    then connectors behind (nearest first), deduplicated by neighbour node.
    """
    line = next((one for one in lines
                 if normalize_runway(runway) in one.ends), None)
    if line is None:
        return []
    own = _along_runway(line, runway, at)
    candidates = []
    for node in layout.runway_nodes:
        if node not in layout.xy or not _in_runway_environment(
                line, layout.xy[node]):
            continue
        for neighbour, _length, _is_runway, _name in layout.edges.get(node, ()):
            if neighbour in layout.runway_nodes or neighbour not in layout.xy:
                continue
            along = _along_runway(line, runway, layout.xy[node])
            candidates.append((along - own, neighbour))
    if not candidates:
        return []
    ahead = sorted(
        [(delta, node) for delta, node in candidates if delta >= -20.0],
        key=lambda item: (item[0], str(item[1])),
    )
    behind = sorted(
        [(delta, node) for delta, node in candidates if delta < -20.0],
        key=lambda item: (abs(item[0]), str(item[1])),
    )
    ranked: list[object] = []
    seen: set[object] = set()
    for _, node in ahead + behind:
        if node not in seen:
            seen.add(node)
            ranked.append(node)
    return ranked


def _arrival_exit(layout: GroundLayout, lines: list[RunwayLine], runway: str,
                  at) -> object | None:
    """The first ranked taxi node a landing rollout can leave ``runway`` by."""
    exits = _arrival_exits(layout, lines, runway, at)
    return exits[0] if exits else None


def _exit_runway_xy(layout: GroundLayout, lines: list[RunwayLine], runway: str,
                    exit_node: object | None, at) -> tuple[float, float] | None:
    """The runway-side node attached to ``exit_node`` for accurate vacate projection."""
    if exit_node is None or exit_node not in layout.xy:
        return None
    line = next((one for one in lines
                 if normalize_runway(runway) in one.ends), None)
    if line is None:
        return None
    own = _along_runway(line, runway, at)
    attached: list[tuple[float, tuple[float, float]]] = []
    for neighbour, _length, _is_runway, _name in layout.edges.get(exit_node, ()):
        if neighbour in layout.runway_nodes and neighbour in layout.xy:
            xy = layout.xy[neighbour]
            if _in_runway_environment(line, xy):
                delta = abs(_along_runway(line, runway, xy) - own)
                attached.append((delta, xy))
    if not attached:
        return None
    attached.sort(key=lambda item: item[0])
    return attached[0][1]

def plan_arrival(layout: GroundLayout, latitude: float, longitude: float,
                 lines: list[RunwayLine], *, airliner: bool, key: str,
                 occupied: list[tuple[float, float, float]] = (),
                 taken: set[int] = frozenset(),
                 runway: str = "", busy: set[str] = frozenset(),
                 min_radius_m: float = 0.0) -> tuple[TaxiPlan | None, str]:
    """From where the aeroplane has stopped to a free stand.

    ``occupied`` and ``taken`` are what :meth:`GroundLayout.free_stands`
    takes: every other aeroplane on the ground, and the stands handed out.
    ``key`` decides which free stand -- the flight's callsign, so the same
    flight is given the same stand every time it lands here, the way a
    schedule gives it the same gate -- and a stand that cannot be reached is
    passed over for the next. ``runway`` is the one just vacated, which the
    route may still be on without being told to cross it; ``busy`` is every
    runway in use, whose pavement the route stays off while a way round
    exists.
    """
    x, z = layout.to_xy(latitude, longitude)
    if not _on_layout(layout, x, z):
        # A just-landed aeroplane is legitimately on the runway, often
        # hundreds of metres from the nearest connector node. That is
        # exactly the start ``_vacate_leg`` exists for: the graph route
        # begins at the exit, and the leg along the strip is prepended.
        # Only a start neither on the taxiway graph nor on the runway
        # just vacated is outside what the planner can honestly route.
        line = next((one for one in lines
                     if normalize_runway(runway) in one.ends), None)
        on_strip = line is not None and _point_to_segment(
            (x, z), line.a, line.b) <= line.half_width_m + 5.0
        if not on_strip:
            return None, "the aeroplane is not on the simulator's taxiways"
    candidates = layout.free_stands(airliner, list(occupied), set(taken),
                                    min_radius_m=min_radius_m)
    if not candidates:
        return None, "no free stand for this aeroplane"
    first = _stable(layout.ident, key) % len(candidates)
    reciprocal = next((line.ends for line in lines
                       if normalize_runway(runway) in line.ends), ()) \
        if runway else ()
    own = {normalize_runway(runway)} | set(reciprocal) if runway else set()
    in_use = own | {normalize_runway(r) for r in busy if r}
    foreign = {normalize_runway(end) for line in lines for end in line.ends
               if normalize_runway(end) not in own}
    no_foreign = in_use | foreign
    closed = closed_runway_edges(
        layout, lines, along=no_foreign, across=in_use - own)
    closed_along = closed_runway_edges(layout, lines, along=no_foreign) \
        if closed else set()
    foreign_along = closed_runway_edges(layout, lines, along=foreign) \
        if closed else set()
    exits = _arrival_exits(layout, lines, runway, (x, z)) if runway else []
    exit_choices = exits or [None]
    tiers = [closed]
    if closed_along != closed:
        tiers.append(closed_along)
    if foreign_along != closed_along:
        tiers.append(foreign_along)
    for stand in candidates[first:] + candidates[:first]:
        taxi = None
        chosen_exit = None
        for tier in tiers:
            for exit_node in exit_choices:
                taxi = layout.to_stand(x, z, stand, closed=tier,
                                       start_node=exit_node)
                if taxi is not None:
                    chosen_exit = exit_node
                    break
            if taxi is not None:
                break
        if taxi is None:
            continue
        nodes = [node for node in taxi.nodes if node is not None]
        exit_xy = (_exit_runway_xy(layout, lines, runway, chosen_exit, (x, z))
                   if runway else None)
        vacate = _vacate_leg(lines, runway, (x, z), list(taxi.points),
                             exit_xy=exit_xy)
        if vacate:
            # ``taxi.points`` already begins where the aeroplane is. The
            # centreline projection belongs after that start, not before
            # it: first the roll along the strip to the exit, then the
            # turn off it. Prepended wholesale it sent the pursuit backwards
            # to the projection and then back to the aeroplane's own point.
            points = [taxi.points[0], *vacate, *taxi.points[1:]]
        else:
            points = list(taxi.points)
        return _plan(layout, nodes, points, lines, {runway, *reciprocal},
                     inbound=True, stand=stand), ""
    return None, "no taxiway path to any free stand"


def _vacate_leg(lines: list[RunwayLine], runway: str, at, points,
                *, exit_xy: tuple[float, float] | None = None,
                ) -> list[tuple[float, float]]:
    """The leg an arrival route owes an aeroplane still on the runway pavement.

    When ``exit_xy`` (the runway-side node attached to the chosen connector)
    is given, projecting that junction avoids placing rapid-exit turn-offs
    far past the intersection. Otherwise falls back to projecting the first
    off-runway vertex in ``points[:8]`` onto the centreline, clamped to the
    strip ends.
    """
    line = next((l for l in lines
                 if normalize_runway(runway) in l.ends), None)
    if line is None or not points:
        return []
    if _point_to_segment(at, line.a, line.b) > line.half_width_m + 5.0:
        return []
    dx, dz = line.b[0] - line.a[0], line.b[1] - line.a[1]
    span = dx * dx + dz * dz
    if not span:
        return []
    if exit_xy is not None:
        t = max(0.0, min(1.0, ((exit_xy[0] - line.a[0]) * dx
                               + (exit_xy[1] - line.a[1]) * dz) / span))
        return [(line.a[0] + t * dx, line.a[1] + t * dz)]
    # A touchdown beside the centreline is still on the pavement, but it is
    # not the exit the route leaves by. Whether or not the caller included
    # the present position in ``points``, do not project that start point:
    # doing so collapsed the vacate leg to the present position and turned
    # the aeroplane straight off the runway.
    for point in points[:8]:
        if math.dist(point, at) < 1.0:
            continue
        if _point_to_segment(point, line.a, line.b) <= line.half_width_m:
            continue
        t = max(0.0, min(1.0, ((point[0] - line.a[0]) * dx
                               + (point[1] - line.a[1]) * dz) / span))
        return [(line.a[0] + t * dx, line.a[1] + t * dz)]
    return []


__all__ = ["TaxiPlan", "RunwayLine", "runway_lines", "crossings",
           "spoken_legs", "stand_under", "avoid_near", "closed_runway_edges",
           "busy_runways", "plan_departure", "plan_arrival", "designator",
           "distance_to_line", "MAX_TAXIWAYS"]
