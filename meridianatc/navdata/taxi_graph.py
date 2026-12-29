"""Taxi routing over an airport's taxiway graph.

Ported from LocalTC (github.com/duckiest428/LocalTC, AGPLv3 -- same license as
MeridianATC): atc_core/airport/geometry.py and taxi_route.py, adapted to plain
dataclasses and the layouts of meridianatc.navdata.aptdat. The graph routes
stand-to-runway and runway-to-stand over the real taxiway network with named
taxiways, runway crossings, hold-short points, wingspan width constraints,
turn-around costs and name-change minimization.
"""

import heapq
import itertools
import math
import re
from dataclasses import dataclass, replace
from functools import cached_property

from .aptdat import AirportLayout, haversine_nm

METERS_PER_NM = 1852.0
METERS_PER_DEG_LAT = 111_320.0


def angle_diff(a, b):
    return abs((a - b + 180) % 360 - 180)


def unit(heading_deg):
    h = math.radians(heading_deg)
    return math.sin(h), math.cos(h)


class LocalFrame:
    """Flat-earth east/north meters around a reference point."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self._m_per_deg_lon = METERS_PER_DEG_LAT * math.cos(math.radians(lat0))

    def to_xy(self, lat, lon):
        return ((lon - self.lon0) * self._m_per_deg_lon,
                (lat - self.lat0) * METERS_PER_DEG_LAT)

    def to_latlon(self, east, north):
        return (self.lat0 + north / METERS_PER_DEG_LAT,
                self.lon0 + east / self._m_per_deg_lon)


@dataclass(frozen=True)
class RunwayEndGeometry:
    ident: str
    heading_true: float
    threshold: tuple  # local east/north meters
    ils_ident: str
    runway: "RunwayGeometry"

    @property
    def has_ils(self):
        return bool(self.ils_ident)


class RunwayGeometry:
    def __init__(self, runway, frame):
        self.runway = runway
        self.center = frame.to_xy(runway.lat, runway.lon)
        self.half_length = runway.length_m / 2
        self.half_width = runway.width_m / 2
        primary_heading = runway.heading_true % 360
        self.ends = (
            self._end(runway.primary.ident, primary_heading, runway.primary.ils_ident),
            self._end(runway.secondary.ident, (primary_heading + 180) % 360,
                      runway.secondary.ils_ident))

    def _end(self, ident, heading, ils):
        ux, uy = unit(heading)
        threshold = (self.center[0] - ux * self.half_length,
                     self.center[1] - uy * self.half_length)
        return RunwayEndGeometry(ident=ident, heading_true=heading,
                                 threshold=threshold, ils_ident=ils, runway=self)

    @property
    def name(self):
        return self.runway.name

    def along_across(self, xy):
        ux, uy = unit(self.ends[0].heading_true)
        dx, dy = xy[0] - self.center[0], xy[1] - self.center[1]
        return dx * ux + dy * uy, dx * uy - dy * ux

    def contains(self, xy, margin_m=0.0):
        along, across = self.along_across(xy)
        return (abs(along) <= self.half_length + margin_m
                and abs(across) <= self.half_width + margin_m)

    def distance_to(self, xy):
        along, across = self.along_across(xy)
        da = max(0.0, abs(along) - self.half_length)
        dc = max(0.0, abs(across) - self.half_width)
        return math.hypot(da, dc)


@dataclass(frozen=True)
class HoldShort:
    point: object
    xy: tuple
    runway: RunwayGeometry
    end: RunwayEndGeometry


PHONETIC = {"alpha": "A", "bravo": "B", "charlie": "C", "delta": "D", "echo": "E",
            "foxtrot": "F", "golf": "G", "hotel": "H", "india": "I", "juliet": "J",
            "kilo": "K", "lima": "L", "mike": "M", "november": "N", "oscar": "O",
            "papa": "P", "quebec": "Q", "romeo": "R", "sierra": "S", "tango": "T",
            "uniform": "U", "victor": "V", "whiskey": "W", "xray": "X", "x-ray": "X",
            "yankee": "Y", "zulu": "Z"}


def taxiway_name(raw):
    """A scenery's taxiway name as ATC says it: "Charlie" -> "C", "Delta3" -> "D3"."""
    name = raw.strip()
    if re.fullmatch(r"[A-Z]{1,2}\d{0,2}", name) or not name:
        return name
    m = re.match(r"([A-Za-z-]+)\s*(\d{0,2})", name)
    if m is None:
        return name
    word, digits = m.group(1).lower(), m.group(2)
    letter = PHONETIC.get(word) or _near_phonetic(word)
    return letter + digits if letter else name


def _near_phonetic(word):
    if len(word) < 3:
        return ""
    for spelled, letter in PHONETIC.items():
        if spelled.startswith(word):
            return letter
        if len(spelled) == len(word) and sum(a != b for a, b in zip(spelled, word)) == 1:
            return letter
    return ""


WINGTIP_CLEAR_M, ROOM_MAX_M = 4.5, 18.0


class AirportGeometry:
    def __init__(self, airport: AirportLayout):
        if any(p.name and taxiway_name(p.name) != p.name for p in airport.taxi_paths):
            airport = replace(airport, taxi_paths=tuple(
                replace(p, name=taxiway_name(p.name)) if p.name else p
                for p in airport.taxi_paths))
        self.airport = airport
        self.frame = LocalFrame(airport.lat, airport.lon)
        land = [r for r in airport.runways if not r.water] or list(airport.runways)
        self.runways = tuple(RunwayGeometry(r, self.frame) for r in land)
        self.hold_taxiways = {}

    @property
    def icao(self):
        return self.airport.icao

    def xy(self, lat, lon):
        return self.frame.to_xy(lat, lon)

    def to_latlon(self, xy):
        return self.frame.to_latlon(xy[0], xy[1])

    @cached_property
    def ends(self):
        return tuple(end for rwy in self.runways for end in rwy.ends)

    def end(self, ident):
        return next((e for e in self.ends if e.ident == ident), None)

    @cached_property
    def hold_shorts(self):
        result = []
        for point in self.airport.taxi_points:
            if not point.is_hold_short or not self.runways:
                continue
            xy = self.xy(point.lat, point.lon)
            runway = min(self.runways, key=lambda r: r.distance_to(xy))
            end = min(runway.ends, key=lambda e: math.dist(e.threshold, xy))
            result.append(HoldShort(point=point, xy=xy, runway=runway, end=end))
        return tuple(result)

    def runway_at(self, lat, lon, margin_m=5.0):
        xy = self.xy(lat, lon)
        return next((r for r in self.runways if r.contains(xy, margin_m)), None)


# ---------------------------------------------------------------------------
# The router
# ---------------------------------------------------------------------------

ROUTABLE = {"taxi", "path", "runway", "parking"}
RUNWAY_EDGE_PENALTY = 4.0
ENTRY_NEARER_M = 300.0
ENTRY_OFF_M = 60.0
FULL_LENGTH_SLACK_M = 150.0
TURN_AROUND_M = 1500.0
SHARP_TURN_DEG = 120.0
START_FREE_M = 100.0
TURN_MEASURE_M = 3.0
CLOSED_PENALTY = 100.0
NAME_CHANGE_M = 150.0
ISLAND_JOIN_M = 400.0
UNNAMED_PENALTY = 3.0
STUB_M = 80.0
NARROW_PENALTY, TOO_NARROW_PENALTY, TOO_NARROW = 2.0, 30.0, 0.65
FIT = 0.9

Node = tuple  # ("point", index) or ("parking", index)


def _narrow(path, need_m):
    if need_m <= 0 or path.width_m <= 0 or path.kind in ("runway", "parking") \
            or path.width_m >= need_m:
        return 1.0
    return TOO_NARROW_PENALTY if path.width_m < need_m * TOO_NARROW else NARROW_PENALTY


def taxiway_width_m(wingspan_m):
    """The taxiway width the wingspan needs (ICAO's letters, roughly)."""
    if wingspan_m <= 0:
        return 0.0
    return {1: 0.0}.get(0, wingspan_m * 0.55 + 3.0)


@dataclass(frozen=True)
class TaxiRoute:
    taxiways: tuple
    crossings: tuple
    hold_short: object
    length_m: float
    nodes: tuple
    hold_point: str = ""

    @property
    def via(self):
        return ", ".join(self.taxiways)


@dataclass(frozen=True)
class _Edge:
    to: Node
    cost: float
    length: float
    name: str
    runway: str


TAXIWAY_NAME = re.compile(r"[A-Z]{1,3}\d{0,3}[A-Z]?")
NUMBERED = re.compile(r"([A-Z]{1,2})(\d{1,3}[A-Z]?)?")


def sayable(name):
    """A scenery's taxiway name as ground says it, or "" when it isn't one."""
    name = re.sub(r"^TWY\s*", "", (name or "").upper().replace("-", "").replace(" ", ""))
    if (link := re.fullmatch(r"LINK(\d{1,3}[A-Z]?)", name)) is not None:
        return f"LINK {link.group(1)}"
    return name if TAXIWAY_NAME.fullmatch(name) else ""


def _root(name):
    found = NUMBERED.fullmatch(name.upper())
    return found.group(1) if found else name


class TaxiGraph:
    def __init__(self, geometry: AirportGeometry, *, closed=frozenset(),
                 wingspan_m=0.0, runway_penalty=RUNWAY_EDGE_PENALTY,
                 turn_cost_m=TURN_AROUND_M, name_change_m=NAME_CHANGE_M):
        self.geometry = geometry
        self.name_change_m = name_change_m
        self.turn_cost_m = turn_cost_m
        airport = geometry.airport
        self.positions = {
            ("point", p.index): geometry.xy(p.lat, p.lon) for p in airport.taxi_points}
        self.positions.update({("parking", s.index): geometry.xy(s.lat, s.lon)
                               for s in airport.parking})
        self.edges = {node: [] for node in self.positions}
        need_m = taxiway_width_m(wingspan_m)
        for index, path in enumerate(airport.taxi_paths):
            if path.kind not in ROUTABLE:
                continue
            a = ("point", path.start)
            b = ("parking", path.end) if path.kind == "parking" else ("point", path.end)
            if a not in self.positions or b not in self.positions:
                continue
            length = math.dist(self.positions[a], self.positions[b])
            unnamed = UNNAMED_PENALTY if path.kind == "path" and not path.name else 1.0
            cost = (length * unnamed
                    * (runway_penalty if path.kind == "runway" else 1.0)
                    * (CLOSED_PENALTY if path.name and path.name in closed else 1.0)
                    * _narrow(path, need_m))
            runway = path.runway if path.kind == "runway" else ""
            name = sayable(path.name)
            self.edges[a].append(_Edge(b, cost, length, name, runway))
            self.edges[b].append(_Edge(a, cost, length, name, runway))
        self._join_islands()
        self._hold_short_runway = {("point", h.point.index): h.runway
                                   for h in geometry.hold_shorts}

    def _join_islands(self):
        """A stand whose lane the scenery left short of the taxiways joined to the
        nearest of them."""
        left = {n for n, edges in self.edges.items() if edges}
        groups = []
        while left:
            group, queue = set(), [left.pop()]
            while queue:
                node = queue.pop()
                if node not in group:
                    group.add(node)
                    queue += [e.to for e in self.edges[node] if e.to not in group]
            left -= group
            groups.append(group)
        if len(groups) < 2:
            return
        groups.sort(key=lambda g: (-len(g), min(g)))
        network = [(a, e) for a in sorted(groups[0]) for e in self.edges[a]
                   if a < e.to and not e.runway and a[0] == e.to[0] == "point"]
        fresh = max((n[1] for n in self.positions if n[0] == "point"), default=0) + 1
        for group in groups[1:]:
            stands = [n for n in group if n[0] == "parking"]
            if not stands:
                continue
            ends = [n for n in sorted(group)
                    if n[0] == "point" and not self._on_runway(n)] or stands
            best = None
            for node in ends:
                px, py = self.positions[node]
                for a, edge in network:
                    (ax, ay), (bx, by) = self.positions[a], self.positions[edge.to]
                    if (min(ax, bx) - px > ISLAND_JOIN_M or px - max(ax, bx) > ISLAND_JOIN_M
                            or min(ay, by) - py > ISLAND_JOIN_M
                            or py - max(ay, by) > ISLAND_JOIN_M):
                        continue
                    dx, dy = bx - ax, by - ay
                    f = (max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy)
                                      / (dx * dx + dy * dy))) if dx or dy else 0.0)
                    at = (ax + dx * f, ay + dy * f)
                    d = math.dist((px, py), at)
                    if (d <= ISLAND_JOIN_M and (best is None or d < best[0])
                            and not self._crosses_runway((px, py), at)):
                        best = (d, node, a, edge, at)
            if best is None:
                continue
            d, node, a, edge, at = best
            near = min((a, edge.to), key=lambda n: math.dist(self.positions[n], at))
            if math.dist(self.positions[near], at) < TURN_MEASURE_M:
                joint = near
            else:
                joint = ("point", fresh)
                fresh += 1
                self.positions[joint] = at
                self.edges[joint] = []
                for end in (a, edge.to):
                    part = math.dist(self.positions[end], at)
                    share = part / edge.length if edge.length else 0.0
                    self._link(joint, end, edge.cost * share, part, edge.name)
            self._link(node, joint, d * UNNAMED_PENALTY, d, "")

    def _link(self, a, b, cost, length, name):
        self.edges[a].append(_Edge(b, cost, length, name, ""))
        self.edges[b].append(_Edge(a, cost, length, name, ""))

    def _crosses_runway(self, a, b):
        steps = max(1, int(math.dist(a, b) // 10))
        return any(r.contains((a[0] + (b[0] - a[0]) * k / steps,
                               a[1] + (b[1] - a[1]) * k / steps))
                   for k in range(steps + 1) for r in self.geometry.runways)

    def nearest_node(self, lat, lon, *, kinds=("point",)):
        xy = self.geometry.xy(lat, lon)
        candidates = [n for n in self.positions
                      if n[0] in kinds and self.edges[n] and not self._on_runway(n)]
        return min(candidates, key=lambda n: math.dist(self.positions[n], xy), default=None)

    def _on_runway(self, node):
        known = self.__dict__.setdefault("_runway_nodes", {})
        on = known.get(node)
        if on is None:
            on = known[node] = any(r.contains(self.positions[node])
                                   for r in self.geometry.runways)
        return on

    def shortest_path(self, start, goals, *, heading=None):
        State = tuple
        first = (start, None)
        dist = {first: 0.0}
        prev = {}
        came = {first: heading}
        on = {first: ""}
        queue = [(0.0, 0, first)]
        counter = 0
        while queue:
            d, _, state = heapq.heappop(queue)
            node = state[0]
            if node in goals:
                steps = [(node, None)]
                while state in prev:
                    state, edge = prev[state]
                    steps.append((state[0], edge))
                steps.reverse()
                return steps
            if d > dist.get(state, math.inf):
                continue
            facing = came[state]
            for edge in self.edges.get(node, ()):
                if edge.to == state[1]:
                    continue
                nd = d + edge.cost
                (ax, ay), (bx, by) = self.positions[node], self.positions[edge.to]
                short = (abs(bx - ax) < TURN_MEASURE_M and abs(by - ay) < TURN_MEASURE_M
                         and math.hypot(bx - ax, by - ay) < TURN_MEASURE_M)
                bearing = facing if short else math.degrees(
                    math.atan2(bx - ax, by - ay)) % 360
                near_start = (heading is None and math.dist(
                    self.positions[node], self.positions[start]) < START_FREE_M)
                if facing is not None and not short and edge.to[0] != "parking" \
                        and not near_start:
                    limit = 100.0 if node == start else SHARP_TURN_DEG
                    if abs((bearing - facing + 180) % 360 - 180) > limit:
                        nd += self.turn_cost_m
                name = on[state]
                if edge.name and not edge.runway and (root := _root(edge.name)) != name:
                    nd += self.name_change_m if name else 0.0
                    name = root
                nxt = (edge.to, node)
                if nd < dist.get(nxt, math.inf):
                    dist[nxt] = nd
                    prev[nxt] = (state, edge)
                    came[nxt] = bearing
                    on[nxt] = name
                    counter += 1
                    heapq.heappush(queue, (nd, counter, nxt))
        return None

    def _along(self, path):
        nodes = [node for node, _ in path]
        points = []
        for a, b in itertools.pairwise(nodes):
            (ax, ay), (bx, by) = self.positions[a], self.positions[b]
            steps = max(1, int(((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5 // 15))
            points += [(ax + (bx - ax) * k / steps, ay + (by - ay) * k / steps)
                       for k in range(steps + 1)]
        return points[1:-1]

    def route(self, start, goals, *, hold_short=None, heading=None):
        path = self.shortest_path(start, goals, heading=heading)
        if path is None:
            return None
        edges = [edge for _, edge in path if edge is not None]
        names = _simplified(_named_runs(edges))
        target = (self.geometry.end(hold_short).runway
                  if hold_short and self.geometry.end(hold_short) else None)
        crossed = [self._hold_short_runway.get(node) for node, _ in path[1:-1]]
        crossed += [next((r for r in self.geometry.runways
                          if edge.runway in r.runway.idents), None)
                    for edge in edges if edge.runway]
        crossed += [r for r in self.geometry.runways if r is not target
                    and any(r.contains(p) for p in self._along(path))]
        crossings = []
        points = [self.positions[node] for node, _ in path]
        along_runways = {r.name for edge in edges if edge.runway
                         for r in self.geometry.runways if edge.runway in r.runway.idents}
        for runway in crossed:
            if (runway is not None and runway is not target
                    and runway.name not in crossings
                    and (runway.name in along_runways or _both_sides(runway, points))):
                crossings.append(runway.name)
        if target is not None and target.name not in crossings and any(
                target.contains(self.positions[node]) for node, _ in path[1:-1]):
            crossings.append(target.name)
        return TaxiRoute(
            taxiways=tuple(names), crossings=tuple(crossings),
            hold_short=hold_short,
            hold_point=edges[-1].name if edges and hold_short else "",
            length_m=round(sum(e.length for e in edges), 1),
            nodes=tuple(node for node, _ in path))

    def departure_route(self, lat, lon, end, *, heading=None):
        """Route to the full-length hold-short point for a runway end."""
        candidates = [h for h in self.geometry.hold_shorts if h.runway is end.runway]
        if not candidates:
            return None
        start = self.nearest_node(lat, lon, kinds=("point", "parking"))
        if start is None:
            return None
        nearest = min(math.dist(h.xy, end.threshold) for h in candidates)
        near = [h for h in candidates
                if math.dist(h.xy, end.threshold) <= nearest + FULL_LENGTH_SLACK_M]
        routes = [(r, math.dist(h.xy, end.threshold)) for h in near
                  if (r := self.route(start, {("point", h.point.index)},
                                      hold_short=end.ident, heading=heading))]
        if not routes:
            return None

        def across(route):
            return any(end.runway.distance_to(self.positions[n]) <= end.runway.half_width
                       for n in route.nodes[:-1] if n in self.positions)

        best, best_d = min(routes, key=lambda rd: (
            end.runway.name in rd[0].crossings or across(rd[0]),
            len(rd[0].crossings), rd[1], rd[0].length_m))
        entries = [(r, d) for node, d in self._entries(end)
                   if d + ENTRY_NEARER_M < best_d
                   and (r := self.route(start, {node}, hold_short=end.ident)) is not None
                   and r.taxiways and end.runway.name not in r.crossings and not across(r)]
        if entries:
            entry, _ = min(entries, key=lambda rd: (len(rd[0].crossings), rd[1],
                                                    rd[0].length_m))
            return replace(entry, hold_point="")
        return best

    def _entries(self, end):
        out = []
        for node, edges in self.edges.items():
            if (node[0] != "point" or node not in self.positions
                    or self._on_runway(node)
                    or end.runway.distance_to(self.positions[node]) > ENTRY_OFF_M):
                continue
            if any(self._on_runway(e.to) and e.to in self.positions
                   and end.runway.contains(self.positions[e.to], 5.0)
                   for e in edges):
                out.append((node, math.dist(self.positions[node], end.threshold)))
        return out

    def parking_route(self, lat, lon, spot=None, *, kind="", heading=None, span_m=0.0):
        """To the nearest parking, or the given spot."""
        goals = {n for n in self.positions
                 if n[0] == "parking" and (spot is None or n[1] == spot)}
        if kind and spot is None:
            kinds = {s.index: s.kind for s in self.geometry.airport.parking}
            wanted = {n for n in goals if kinds.get(n[1], "").startswith(kind)}
            goals = wanted or goals
        if span_m and spot is None:
            radius = {s.index: s.radius_m for s in self.geometry.airport.parking}
            fits = {n for n in goals if radius.get(n[1], 0.0) * 2 >= span_m * FIT}
            goals = fits or goals
        start = self.nearest_node(lat, lon)
        if start is None or not goals:
            return None
        return self.route(start, goals, heading=heading)

    def route_latlon(self, route):
        """The route's nodes as lat/lon waypoints in order."""
        out = []
        for node in route.nodes:
            if node in self.positions:
                out.append(self.geometry.to_latlon(self.positions[node]))
        return out

    def taxiway_at(self, lat, lon, within_m=60.0):
        """The named taxiway at a position, "" for none."""
        p = self.geometry.xy(lat, lon)
        best = (within_m, "")
        for node, edges in self.edges.items():
            a = self.positions[node]
            if abs(a[0] - p[0]) > 400 or abs(a[1] - p[1]) > 400:
                continue
            for edge in edges:
                if edge.runway or not edge.name:
                    continue
                b = self.positions[edge.to]
                dx, dy = b[0] - a[0], b[1] - a[1]
                f = (max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy)
                                  / (dx * dx + dy * dy))) if dx or dy else 0.0)
                best = min(best, (math.dist(p, (a[0] + dx * f, a[1] + dy * f)), edge.name))
        return best[1]


BACK_EXIT_DEG = 100.0
FAST_EXIT_DEG = 45.0
FAST_EXIT_KT = 55.0
SQUARE_EXIT_KT = 15.0
ROLLOUT_DECEL_MS2 = 2.5


def _both_sides(runway, points):
    across = [runway.along_across(p)[1] for p in points]
    side = runway.half_width
    return min(across) < -side and max(across) > side


def _named_runs(edges):
    runs = []
    for edge in edges:
        if not edge.name:
            continue
        if runs and runs[-1][0] == edge.name:
            runs[-1][1] += edge.length
        else:
            runs.append([edge.name, edge.length])
    i = 1
    while i < len(runs) - 1:
        if runs[i][1] < STUB_M and runs[i - 1][0] == runs[i + 1][0]:
            runs[i - 1][1] += runs[i][1] + runs[i + 1][1]
            del runs[i:i + 2]
        else:
            i += 1
    return [name for name, _ in runs]


def _simplified(names):
    def root(name):
        found = NUMBERED.fullmatch(name.upper())
        return found.group(1) if found and found.group(2) else None

    out = []
    i = 0
    while i < len(names):
        j = i
        while (j + 1 < len(names) and root(names[i]) is not None
               and root(names[j + 1]) == root(names[i])):
            j += 1
        name = root(names[i]) if j > i else names[i]
        if not out or out[-1] != name:
            out.append(name)
        i = j + 1
    return out
