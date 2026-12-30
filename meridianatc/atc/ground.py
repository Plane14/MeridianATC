"""The airport on the ground: stands, taxiways, and getting between them.

The traffic used to be placed on the ground rather than moved on it. A
departure sat at a point a third of a mile from the middle of the airport --
on grass, on a runway, on the pilot's own stand -- and then appeared at the
holding point, and then on the runway, each a jump of hundreds of metres. With
the simulator drawing every one of them, that is an aeroplane teleporting past
the pilot's window, and nothing stopped it being put where the pilot already
was.

The simulator knows the airport. Its facility API gives every taxi node,
every stand, and every segment between them, with the taxiway's name (read
by :mod:`meridianatc.integrations.taxiways`). This is that network as a graph,
and what the traffic needs from it:

* a free stand to start from or finish at, never one the pilot or another
  aeroplane is on;
* a route along real taxiways, in the taxiways' own names for the clearance;
* where to hold short of the departure runway, and where to join it;
* the first exit ahead of an aeroplane slowing down on the runway;
* moving along a route at taxi speed, pushing back off a stand first.

Everything here is in metres on a flat plane around the airport's reference
point, which is what the simulator's offsets are. An airport is a few
kilometres across, so the flat plane is good to well under a metre.

Deciding whether an aeroplane may move -- somebody ahead, an intersection
somebody else has, a runway that is not free -- is the traffic's business and
lives in :mod:`meridianatc.atc.traffic`. This only says where things are.
"""

from __future__ import annotations

import heapq
import math
import random
from dataclasses import dataclass, field

EARTH_M = 6_371_008.8

# What the simulator calls each kind of segment. Vehicle lanes and roads are
# on the same graph and are no place for an aeroplane.
PATH_TAXI = 1
PATH_RUNWAY = 2
PATH_PARKING = 3
# The SDK's "PATH", and a taxiway as most of the large default airports
# describe one: Kennedy has 3114 segments of it and not one of type 1,
# Heathrow 5449 and none. Madeira, which this was written against, uses
# type 1, so for a while every big airport was a few stands joined to
# nothing. 5 is a closed taxiway, 6 and 7 are vehicle lanes and roads.
PATH_PATH = 4
PATH_VEHICLE_LANE = 6
PATH_ROAD = 7

# Which stands are gates, and which are ramps, by the simulator's own numbers.
# Fuel pads, docks and vehicle parking are not stands.
_GATES = frozenset({8, 9, 10, 15})
_RAMPS = frozenset({1, 2, 3, 4, 5, 6, 14})

# How big a stand has to be for each kind of aeroplane, by the radius the
# simulator gives it. An A320 is 36 m across; a Cessna 11.
AIRLINER_RADIUS_M = 15.0
LIGHT_RADIUS_M = 5.0

# Room to leave around somebody else when choosing a stand for a new
# aeroplane: their own stand's radius and this much again.
STAND_CLEARANCE_M = 15.0

# How far from the runway centreline an aeroplane waits to be told it may go
# on. Airliners hold further back than this at big fields; this is the floor
# that keeps a waiting tail out of the way of one landing.
HOLD_OFF_CENTRELINE_M = 45.0

# A taxiway joining the runway further than this from the threshold is an
# intersection departure. Allowed -- it is what happens -- but the one nearest
# the end is always preferred, and a clearance from anywhere else names the
# taxiway it joins at (FAA JO 7110.65 3-7-1).
INTERSECTION_M = 60.0
# The drive onto the runway ends this far past the entry node -- far
# enough for the aeroplane to be on the centreline pointing down it.
PAST_ENTRY_M = 40.0
# What the drive on the pavement itself costs per metre, and the 180 at
# the departure end: the way an entry is priced against the next one
# down the strip. The taxi leg's own pace is TAXI_MS, below.
BACKTRACK_MS = 5.0
TURN_S = 45.0

# Taxi speeds, in metres a second. A straight is taken at twenty knots, a
# corner at ten, and a pushback at a walking pace. They were fifteen and seven,
# reached and left in an instant, and an airliner went from one to the other
# at every node -- which, written to the simulator once an engine tick, was a
# jump of a few metres and a heading snapped round at every corner.
TAXI_MS = 10.3
TURN_MS = 5.1
PUSH_MS = 1.4
# A turn sharper than this is taken at TURN_MS; one sharper than SHARP_DEG
# (back along a taxiway, a 180 at a runway end) at walking pace; and the end
# of a pushback, where it stops and sets off the other way, from a stop.
TURN_DEG = 30.0
SHARP_DEG = 100.0
SHARP_MS = 2.5
# How fast it gets going and how hard it slows, metres a second squared: an
# airliner on idle thrust and a gentle brake. BRAKE_HARD_MS2 is the brake for
# traffic suddenly ahead, a firm but not an emergency stop.
TAXI_ACCEL_MS2 = 0.6
TAXI_BRAKE_MS2 = 0.9
BRAKE_HARD_MS2 = 1.6
PUSH_ACCEL_MS2 = 0.8
# Integration slice: a tick may be five seconds, and a corner is closer than
# that at taxi speed.
_SLICE_S = 0.25
# How far ahead a corner is looked for, metres: more than the braking
# distance from TAXI_MS to a stop.
_LOOK_M = 120.0

# Runway segments cost this much more than taxiway ones, so a route crosses a
# runway where it has to and never uses one as a taxiway if there is another
# way round.
RUNWAY_COST = 6.0


# How far either side of a runway's centreline counts as on it. Half a wide
# runway and a little more.
RUNWAY_HALF_M = 30.0

# How far off the centreline the junction between the taxiways and the
# runway environment may sit and still be a runway entry. SimConnect joins
# them on the pavement itself; X-Plane's apt.dat joins them at the holding
# bars, a couple of hundred metres out.
ENTRY_ACROSS_M = 250.0


def _to_segment(x: float, z: float, ax: float, az: float, bx: float,
                bz: float) -> float:
    """Distance from a point to a segment."""
    dx, dz = bx - ax, bz - az
    length = dx * dx + dz * dz
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((x - ax) * dx
                                                    + (z - az) * dz) / length))
    return math.hypot(x - (ax + t * dx), z - (az + t * dz))


def _heading(dx: float, dz: float) -> float:
    return math.degrees(math.atan2(dx, dz)) % 360.0


def _turn(a: float, b: float) -> float:
    return abs((b - a + 540.0) % 360.0 - 180.0)


@dataclass(frozen=True)
class Stand:
    index: int
    x: float
    z: float
    heading: float
    radius: float
    kind: int
    number: int

    @property
    def gate(self) -> bool:
        return self.kind in _GATES


@dataclass
class Taxiing:
    """An aeroplane's way along the ground, and how far along it is.

    ``points`` are metres in the layout's plane. The first ``push`` of them
    are driven backwards -- a pushback, with the nose still pointing the way
    it was parked -- and ``nodes`` are the graph nodes the points came from,
    None for a point that is not one (the start, a point on a centreline).
    """

    points: list[tuple[float, float]]
    nodes: list[object]
    push: int = 0
    index: int = 1
    # Whether the last point is on a runway centreline and the aeroplane
    # should end up pointing along it.
    face: float | None = None
    # The taxiway names, for the clearance.
    names: list[str] = field(default_factory=list)
    blocked_since: float | None = None
    # An arrival stops here, clear of the runway, until its way to the stand
    # is not somebody else's the other way (``cleared``).
    hold_at: int | None = None
    cleared: bool = False
    # How fast it is going along the route, metres a second; below zero for
    # a route not yet started, which takes the aeroplane's own speed (an
    # arrival turning off at thirty knots does not stop to begin its taxi).
    speed: float = -1.0

    @property
    def done(self) -> bool:
        return self.index >= len(self.points)

    def remaining_edges(self) -> set[tuple[object, object]]:
        found = set()
        for a, b in zip(self.nodes[self.index - 1:], self.nodes[self.index:], strict=False):
            if a is not None and b is not None:
                found.add((a, b))
        return found


class GroundLayout:
    """One airport's taxi network, from the simulator."""

    def __init__(self, ident: str, latitude: float, longitude: float,
                 points: list, parkings: list, paths: list,
                 names: list[str], flows: list | None = None):
        self.ident = (ident or "").upper()
        # The airport's ATC traffic flows, where the scenery source carries
        # them (X-Plane apt.dat; atc.flows). MSFS's facility data has no
        # equivalent, so an empty list is the common case and callers fall
        # back to weather-chosen runways.
        self.flows = list(flows or [])
        self.latitude = float(latitude)
        self.longitude = float(longitude)
        self._cos = math.cos(math.radians(self.latitude))
        # Nodes are ("p", i) for a taxi point and ("k", j) for a stand.
        self.xy: dict[object, tuple[float, float]] = {}
        for index, (_kind, _orientation, x, z) in enumerate(points):
            self.xy[("p", index)] = (float(x), float(z))
        self.stands: list[Stand] = []
        for index, row in enumerate(parkings):
            kind, _point_kind, _name, _suffix, number, _orientation, \
                heading, radius, x, z = row[:10]
            stand = Stand(index, float(x), float(z), float(heading) % 360.0,
                          float(radius), int(kind), int(number))
            self.xy[("k", index)] = (stand.x, stand.z)
            self.stands.append(stand)
        self.names = list(names)
        # node -> [(neighbour, metres, is_runway, taxiway name)]
        self.edges: dict[object, list[tuple[object, float, bool, str]]] = {}
        self.runway_nodes: set[object] = set()
        # apt.dat 1204 active zones, X-Plane only: frozenset({node, node})
        # -> [("arrival"|"departure"|"ils", runway ends)] -- the scenery
        # author's own marking of the runway environment, which the
        # hold-short and crossing logic can trust where geometry would
        # only guess. Empty under MSFS, whose facility data has none.
        self.active_zones: dict = {}
        # apt.dat 1301 stand metadata, X-Plane only: stand index ->
        # (size code, op type, airline ICAO codes). The stand pickers
        # read the airline list to give a carrier its own gates; empty
        # under MSFS.
        self.stand_meta: dict = {}
        # The service roads, a graph of their own: a bus driven across the
        # apron in a straight line from wherever it was to beside the
        # aeroplane went over grass and through parked traffic, and the
        # simulator's own waypoint driver, given the same two ends, drove it
        # "somewhat haphazardly" and ignored the markings. Kept apart from
        # ``edges`` so no aeroplane is ever routed down a road. Madeira has
        # 405 segments of them in five pieces; a stand's nearest is 17-56 m
        # off, and the last of that is the vehicle's own drive in.
        self.roads: dict[object, list[tuple[object, float]]] = {}
        for kind, _width, _number, _designator, start, end, name, *_ in paths:
            a = ("p", int(start))
            if kind in (PATH_VEHICLE_LANE, PATH_ROAD):
                b = ("p", int(end))
                if a in self.xy and b in self.xy and a != b:
                    length = math.dist(self.xy[a], self.xy[b])
                    self.roads.setdefault(a, []).append((b, length))
                    self.roads.setdefault(b, []).append((a, length))
                continue
            if kind == PATH_PARKING:
                b = ("k", int(end))
            elif kind in (PATH_TAXI, PATH_RUNWAY, PATH_PATH):
                b = ("p", int(end))
            else:
                continue
            if a not in self.xy or b not in self.xy or a == b:
                continue
            label = self.names[name] if 0 <= name < len(self.names) else ""
            runway = kind == PATH_RUNWAY
            if runway:
                self.runway_nodes.update((a, b))
            length = math.dist(self.xy[a], self.xy[b])
            self.edges.setdefault(a, []).append((b, length, runway, label))
            self.edges.setdefault(b, []).append((a, length, runway, label))
        # A node on the runway surface is a runway node whatever the segments
        # into it are called. Madeira has taxi nodes a metre off the
        # centreline that no runway segment touches, and an aeroplane was
        # driven through one of them, across the runway, in front of a
        # departure on its takeoff roll.
        segments = [(self.xy[a], self.xy[b])
                    for a in self.runway_nodes
                    for b, _, runway, _ in self.edges.get(a, ())
                    if runway]
        for node, (x, z) in self.xy.items():
            if node[0] != "p" or node in self.runway_nodes:
                continue
            if any(_to_segment(x, z, *p, *q) <= RUNWAY_HALF_M
                   for p, q in segments):
                self.runway_nodes.add(node)

    @classmethod
    def from_dict(cls, data: dict) -> GroundLayout:
        return cls(data["ident"], data["latitude"], data["longitude"],
                   data["points"], data["parkings"], data["paths"],
                   data.get("names", []), data.get("flows"))

    def __bool__(self) -> bool:
        return bool(self.stands) and bool(self.edges)

    # -- coordinates ------------------------------------------------------

    def to_xy(self, latitude: float, longitude: float) -> tuple[float, float]:
        x = math.radians(longitude - self.longitude) * EARTH_M * self._cos
        z = math.radians(latitude - self.latitude) * EARTH_M
        return x, z

    def to_latlon(self, x: float, z: float) -> tuple[float, float]:
        latitude = self.latitude + math.degrees(z / EARTH_M)
        longitude = self.longitude + math.degrees(x / (EARTH_M * self._cos))
        return latitude, longitude

    # -- routes -----------------------------------------------------------

    def route(self, start: object, goal: object,
              avoid: set[object] | None = None,
              closed: set[tuple[object, object]] | None = None
              ) -> list[object]:
        """The cheapest way from one node to another, or [] if there is none.

        Stands are ends only: a route never cuts through somebody else's
        stand on the way past. ``avoid`` keeps whole nodes out of the way;
        ``closed`` keeps single edges out -- the segments running along an
        in-use runway, where a taxi route has no business while a way round
        exists (:meth:`strip_edges`).
        """
        if start not in self.edges or goal not in self.edges:
            return []
        avoid = avoid or set()
        closed = closed or set()
        start_state: tuple[object | None, object] = (None, start)
        best: dict[tuple[object | None, object], float] = {start_state: 0.0}
        came: dict[tuple[object | None, object], tuple[object | None, object]] = {}
        queue: list[tuple[float, int, tuple[object | None, object]]] = [
            (0.0, 0, start_state)
        ]
        count = 0
        goal_state: tuple[object | None, object] | None = None
        while queue:
            cost, _, state = heapq.heappop(queue)
            prev, node = state
            if node == goal:
                goal_state = state
                break
            if cost > best.get(state, math.inf):
                continue
            for other, length, runway, _ in self.edges.get(node, ()):
                if other in avoid and other != goal:
                    continue
                if other[0] == "k" and other != goal:
                    continue
                if (node, other) in closed or (other, node) in closed:
                    continue
                step = length * (RUNWAY_COST if runway else 1.0)
                if (prev is not None and prev in self.xy
                        and node in self.xy and other in self.xy):
                    px, pz = self.xy[prev]
                    nx, nz = self.xy[node]
                    ox, oz = self.xy[other]
                    turn = _turn(_heading(nx - px, nz - pz),
                                 _heading(ox - nx, oz - nz))
                    if turn > SHARP_DEG:
                        step += 25.0
                    elif turn > TURN_DEG:
                        step += 8.0
                nxt = (node, other)
                if cost + step < best.get(nxt, math.inf):
                    best[nxt] = cost + step
                    came[nxt] = state
                    count += 1
                    heapq.heappush(queue, (cost + step, count, nxt))
        if goal_state is None:
            return []
        path = [goal_state[1]]
        cur = goal_state
        while cur != start_state:
            cur = came[cur]
            path.append(cur[1])
        return path[::-1]

    def road_route(self, start: tuple[float, float],
                   goal: tuple[float, float],
                   ending=None) -> list[tuple[float, float]]:
        """The way along the service roads from one point to another: the
        road nodes in order, from the one nearest ``start`` to the one
        nearest ``goal``. [] when there are no roads, or the two nearest are
        on roads that do not join -- the caller drives straight instead.

        ``ending`` is a test a road end must pass, on its (x, z): the last
        stretch from the road to a stand is driven straight, so a bus whose
        nearest road ran behind the aeroplane drove under its wing."""
        if not self.roads:
            return []
        first = self._nearest_road(*start)
        last = self._nearest_road(*goal, ending=ending)
        if last is None:
            return []
        best = {first: 0.0}
        came: dict[object, object] = {}
        queue = [(0.0, 0, first)]
        count = 0
        while queue:
            cost, _, node = heapq.heappop(queue)
            if node == last:
                break
            if cost > best.get(node, math.inf):
                continue
            for other, length in self.roads[node]:
                if cost + length < best.get(other, math.inf):
                    best[other] = cost + length
                    came[other] = node
                    count += 1
                    heapq.heappush(queue, (cost + length, count, other))
        if last not in best:
            return []
        nodes = [last]
        while nodes[-1] != first:
            nodes.append(came[nodes[-1]])
        return [self.xy[node] for node in reversed(nodes)]

    def road_start(self, goal: tuple[float, float], metres: float,
                   ending=None) -> tuple[float, float] | None:
        """Somewhere on the roads that join the one nearest ``goal``, as
        close to ``metres`` away along them as there is: where a bus comes
        from, out of sight of the stand rather than appearing beside it.
        Madeira's roads are five pieces that do not meet, so a point picked
        by distance alone was as often on a road with no way to the stand.
        ``ending`` as for :meth:`road_route`."""
        if not self.roads:
            return None
        first = self._nearest_road(*goal, ending=ending)
        if first is None:
            return None
        best = {first: 0.0}
        queue = [(0.0, 0, first)]
        count = 0
        while queue:
            cost, _, node = heapq.heappop(queue)
            if cost > best.get(node, math.inf):
                continue
            for other, length in self.roads[node]:
                if cost + length < best.get(other, math.inf):
                    best[other] = cost + length
                    count += 1
                    heapq.heappush(queue, (cost + length, count, other))
        node = min(best, key=lambda n: abs(best[n] - metres))
        return self.xy[node]

    def _nearest_road(self, x: float, z: float, ending=None) -> object | None:
        nodes = [node for node in self.roads
                 if ending is None or ending(self.xy[node])]
        if not nodes:
            return None
        return min(nodes, key=lambda node: math.hypot(
            self.xy[node][0] - x, self.xy[node][1] - z))

    def names_along(self, nodes: list[object]) -> list[str]:
        """The taxiways a route uses, in order, each once."""
        found: list[str] = []
        for a, b in zip(nodes, nodes[1:], strict=False):
            for other, _length, runway, label in self.edges.get(a, ()):
                if other == b:
                    if label and not runway and (not found
                                                 or found[-1] != label):
                        found.append(label)
                    break
        return found

    def nearest_node(self, x: float, z: float,
                     taxi_only: bool = True) -> object | None:
        best, found = math.inf, None
        for node, (nx, nz) in self.xy.items():
            if node[0] != "p" or node not in self.edges:
                continue
            if taxi_only and node in self.runway_nodes:
                continue
            distance = math.hypot(nx - x, nz - z)
            if distance < best:
                best, found = distance, node
        return found

    # -- stands -----------------------------------------------------------

    def stand_at(self, x: float, z: float) -> Stand | None:
        """The stand an aeroplane at this point is standing on, if any.

        The nearest gate or ramp whose radius reaches the point, with a
        little slack: the simulator parks an aeroplane's reference point a
        few metres off the stand's centre, and an FSLTL aeroplane is parked
        by the simulator, not by this.
        """
        best: Stand | None = None
        best_distance = float("inf")
        for stand in self.stands:
            if stand.kind not in _GATES and stand.kind not in _RAMPS:
                continue
            distance = math.hypot(stand.x - x, stand.z - z)
            if distance <= max(stand.radius, 10.0) + 5.0 and distance < best_distance:
                best, best_distance = stand, distance
        return best

    def stands_for(self, airliner: bool,
                   min_radius_m: float = 0.0) -> list[Stand]:
        """Every stand this size of aeroplane fits on and can taxi from.

        ``min_radius_m`` is the aircraft class's own figure
        (:func:`meridianatc.atc.aircraft_class.stand_radius_m`) when it is
        finer than the airliner/light divide -- a business jet wants more
        room than a piston single, and less than a 737.
        """
        wanted = max(AIRLINER_RADIUS_M if airliner else LIGHT_RADIUS_M,
                     min_radius_m)
        return [stand for stand in self.stands
                if ("k", stand.index) in self.edges
                and (stand.kind in _GATES or stand.kind in _RAMPS)
                and stand.radius >= wanted]

    def free_stand(self, airliner: bool,
                   occupied: list[tuple[float, float, float]],
                   taken: set[int], choose=None,
                   min_radius_m: float = 0.0,
                   gate: bool | None = None,
                   airlines: frozenset | None = None) -> Stand | None:
        """A stand this aeroplane fits on that nobody is on or near.

        ``occupied`` is (x, z, radius) for everything already on the ground --
        the pilot first among them -- and ``taken`` the stands already given
        out. ``choose`` picks among the candidates; the first is taken without
        one. ``airlines`` is the arriving carrier's ICAO codes, matched
        against apt.dat's 1301 stand metadata where the layout carries it.
        """
        candidates = self.free_stands(airliner, occupied, taken,
                                      min_radius_m=min_radius_m, gate=gate,
                                      airlines=airlines)
        if not candidates:
            return None
        return choose(candidates) if choose else candidates[0]

    def free_stands(self, airliner: bool,
                    occupied: list[tuple[float, float, float]],
                    taken: set[int],
                    min_radius_m: float = 0.0,
                    gate: bool | None = None,
                    airlines: frozenset | None = None) -> list[Stand]:
        """Every stand :meth:`free_stand` would choose from, in layout order.

        Public because the pilot's own stand is chosen from the same list
        (:mod:`meridianatc.atc.taxi`) and has to try the next one when the first
        cannot be reached.
        """
        candidates = []
        for stand in self.stands_for(airliner, min_radius_m):
            if stand.index in taken:
                continue
            if any(math.hypot(stand.x - x, stand.z - z)
                   < stand.radius + radius + STAND_CLEARANCE_M
                   for x, z, radius in occupied):
                continue
            candidates.append(stand)
        if candidates:
            # The stand for the kind of flight: an airline to the gates
            # while one is free, anything else off them -- the jetway and
            # the passengers are what a gate is for, a light aeroplane
            # parked under one is not where the next arrival goes, and a
            # freighter's crew is not walking through the terminal. ``gate``
            # is the caller's say so: the size flag by default.
            suited = [c for c in candidates
                      if c.gate == (airliner if gate is None else gate)]
            if suited:
                candidates = suited
        if candidates and not airliner:
            # A light aeroplane goes to the light ramp while there is room
            # on it, and takes an airliner's stand only when there is not.
            small = [c for c in candidates if c.radius < AIRLINER_RADIUS_M]
            candidates = small or candidates
        if candidates and airlines:
            # apt.dat's 1301 airline list is the stand's own say-so of who
            # it is for: the carrier's aeroplane takes its stands while
            # one is free, and anyone else's when there is not -- the same
            # kind of preference the gate and ramp layers give, and empty
            # everywhere the layout carries no metadata (MSFS).
            matched = [c for c in candidates
                       if airlines & set(
                           (self.stand_meta.get(c.index)
                            or (None, None, ()))[2])]
            candidates = matched or candidates
        return candidates

    # -- the runway -------------------------------------------------------

    def runway_frame(self, x: float, z: float, threshold: tuple[float, float],
                     heading: float) -> tuple[float, float]:
        """(along, across) in metres from a threshold, along its heading."""
        tx, tz = threshold
        dx, dz = x - tx, z - tz
        rad = math.radians(heading)
        along = dx * math.sin(rad) + dz * math.cos(rad)
        across = dx * math.cos(rad) - dz * math.sin(rad)
        return along, across

    # A segment on a runway's pavement counts as running along it -- the
    # thing a taxi clearance should not have the aeroplane doing on an
    # in-use runway -- when it points this close to the runway's heading
    # (either way); squarer edges are it crossing the strip.
    STRIP_ALONG_DEG = 35.0

    def strip_edges(self, threshold: tuple[float, float], heading: float,
                    length_m: float) -> tuple[set, set]:
        """The edges lying on this runway, as (along, crossing) node pairs.

        ``along`` is the runway-flagged edges running with the centreline:
        taxiing down the runway. ``crossing`` is every edge that gets an
        aeroplane onto, off, or over the pavement without running down it:
        a connector in from the holding bars, a taxiway through it, one
        runway's pavement over another's. Closing ``along`` keeps a taxi
        route off the strip; closing ``crossing`` too keeps it from even
        stepping onto it -- the fallback for a runway it may not be on at
        all is the caller's, when no other way exists.
        """
        margin = RUNWAY_HALF_M * 1.5

        def on(x: float, z: float) -> bool:
            along, across = self.runway_frame(x, z, threshold, heading)
            return -50.0 <= along <= length_m + 50.0 and abs(across) <= margin

        def crosses_box(ax: float, az: float, bx: float, bz: float) -> bool:
            a1, c1 = self.runway_frame(ax, az, threshold, heading)
            a2, c2 = self.runway_frame(bx, bz, threshold, heading)
            lo_a, hi_a = -50.0, length_m + 50.0
            lo_c, hi_c = -margin, margin
            t0, t1 = 0.0, 1.0
            for p_val, q_val in (
                (-(a2 - a1), a1 - lo_a),
                (a2 - a1, hi_a - a1),
                (-(c2 - c1), c1 - lo_c),
                (c2 - c1, hi_c - c1),
            ):
                if p_val == 0.0:
                    if q_val < 0.0:
                        return False
                else:
                    r = q_val / p_val
                    if p_val < 0.0:
                        t0 = max(t0, r)
                    else:
                        t1 = min(t1, r)
                    if t0 > t1:
                        return False
            return True

        along_edges: set = set()
        crossing_edges: set = set()
        for a, near in self.edges.items():
            for b, _length, runway, _label in near:
                if (b, a) in along_edges or (b, a) in crossing_edges:
                    continue
                ax, az = self.xy[a]
                bx, bz = self.xy[b]
                in_a, in_b = on(ax, az), on(bx, bz)
                if not (in_a or in_b):
                    if crosses_box(ax, az, bx, bz):
                        crossing_edges.add((a, b))
                    continue
                if in_a != in_b:
                    crossing_edges.add((a, b))
                    continue
                turn = _turn(_heading(bx - ax, bz - az), heading)
                if runway and (turn <= self.STRIP_ALONG_DEG
                               or turn >= 180.0 - self.STRIP_ALONG_DEG):
                    along_edges.add((a, b))
                else:
                    crossing_edges.add((a, b))
        return along_edges, crossing_edges

    def entries(self, threshold: tuple[float, float], heading: float,
                length_m: float, *,
                max_along_m: float | None = None,
                end_slack_m: float = 0.0
                ) -> list[tuple[float, object]]:
        """Where taxiways meet this runway, as (metres from the threshold,
        node), nearest the threshold first.

        ``max_along_m`` is a strict cap for callers -- a LAHSO arrival's
        protected intersection -- and ``end_slack_m`` is the old departure
        tolerance for a junction just past the published end. A caller
        asking for a hard rollout limit gets neither.
        """
        found = []
        # Two junction shapes: a node on the runway surface that a taxiway
        # also touches (the SimConnect shape -- ``runway_nodes`` holds it
        # whether or not any path reaches it, and Kennedy has one that none
        # does), and a node where a taxiway segment meets a runway segment
        # anywhere, which is apt.dat's shape -- the link from the holding
        # bars in is the runway segment, so the meeting point is out at the
        # bars, not on the pavement.
        junctions = {node for node, near in self.edges.items()
                     if node[0] == "p" and
                     {runway for _, _, runway, _ in near} == {True, False}}
        for node in self.runway_nodes | junctions:
            if not any(not runway
                       for _, _, runway, _ in self.edges.get(node, ())):
                continue
            along, across = self.runway_frame(*self.xy[node], threshold,
                                              heading)
            if node in junctions and abs(across) > RUNWAY_HALF_M:
                # Out at the bars, then: the marked link from it is the
                # paved connector, and the strip is its far end. The
                # entry is where the link lands -- route the hold and
                # the line-up through the connector, not at the bars a
                # connector-width short of the pavement, where the leg
                # drawn to the centreline cuts the infield corner.
                joined = self._down_the_link(node, threshold, heading)
                if joined is None:
                    # A mixed taxi/runway junction whose marked edges are
                    # somebody else's crossing, or a runway fragment that
                    # never reaches this strip, is not an entry onto this
                    # runway at all.
                    continue
                node = joined
                along, across = self.runway_frame(*self.xy[node],
                                                  threshold, heading)
            upper = length_m + max(0.0, end_slack_m)
            if max_along_m is not None:
                upper = min(upper, max_along_m)
            if abs(across) > ENTRY_ACROSS_M \
                    or not -150.0 <= along <= upper:
                continue
            if not any(node == entry for _, entry in found):
                found.append((along, node))
        # The node breaks a tie. ``runway_nodes`` is a set of tuples holding
        # a string, whose order changes with the interpreter's hash seed, and
        # two entries the same distance from the threshold would otherwise
        # give the pilot a different taxi on a different day.
        found.sort(key=lambda item: (item[0], item[1]))
        return found

    def _down_the_link(self, node: object,
                       threshold: tuple[float, float], heading: float
                       ) -> object | None:
        """Where a junction's runway-marked link reaches the strip.

        The junction sits at the holding bars and the marked edges from
        it are the paved connector; the first node on the pavement is
        the answer, or None where the link never gets there. Walks
        toward the centreline -- a connector that dog-legs is followed,
        and eight hops is longer than any real link.
        """
        seen = {node}
        here = node
        for _ in range(8):
            best = None
            for other, _metres, runway, _name in self.edges.get(here, ()):
                if not runway or other in seen or other[0] != "p":
                    continue
                _, across = self.runway_frame(*self.xy[other], threshold,
                                              heading)
                if best is None or abs(across) < best[0]:
                    best = (abs(across), other)
            if best is None:
                return None
            _, here = best
            seen.add(here)
            _, across = self.runway_frame(*self.xy[here], threshold,
                                          heading)
            if abs(across) <= RUNWAY_HALF_M:
                return here
        return None

    def departure(self, stand: Stand | None, start_xy: tuple[float, float],
                  threshold: tuple[float, float], heading: float,
                  length_m: float, avoid: set[object] | None = None,
                  closed: set[tuple[object, object]] | None = None,
                  need_m: float = 0.0,
                  prefer_intersection: bool = False
                  ) -> tuple[Taxiing, Taxiing] | None:
        """From a stand (or wherever it is) to the holding point, and from
        there onto the runway.

        Two legs, because they are two clearances: taxi to the holding point,
        and then -- later, when the tower says so -- line up.

        The entry is the cheapest of them in time -- taxi on its taxiways
        at taxi pace, then whatever of the runway it has to drive to the
        threshold at backtrack pace, plus the turn-round -- among the ones
        whose runway left still flies the takeoff (``need_m``, the type's
        takeoff-distance figure; zero asks only for somewhere to roll).
        An intersection entry near the aeroplane then beats the long taxi
        to full length, where before the entry nearest the threshold won
        whatever the drive to it cost -- which, when the only way to it
        was the strip itself, was the whole runway, backtracked.

        ``prefer_intersection`` is a pilot who asks for one: among the
        entries that still leave the takeoff distance ahead, one joined
        past the threshold is picked at random -- a different habit from
        a different crew, which is what the choice models -- with the
        cheapest entry kept where the runway offers no intersection at
        all, because asking is not a way onto a runway that is not there.
        """
        found = self.entries(threshold, heading, length_m,
                             end_slack_m=150.0)
        entries = [(along, node) for along, node in found
                   if length_m - along - PAST_ENTRY_M >= need_m] \
            or found[:1]
        if stand is not None:
            start = ("k", stand.index)
        else:
            start = self.nearest_node(*start_xy)
        if start is None:
            return None
        best = None
        options: list = []
        for along, entry in entries:
            if start == entry:
                # The aeroplane is already at this entry's holding
                # point: there is no taxi to plan, only the way onto
                # the runway. Skipping it as "no route" below is how an
                # aeroplane parked at the field's only entry gets told
                # an invented route instead.
                options.append((0.0, [entry], [entry], along, entry, 0))
                if best is None or best[0] > 0.0:
                    best = options[-1]
                continue
            nodes = (self.route(start, entry, avoid, closed=closed)
                     if closed else self.route(start, entry, avoid))
            if len(nodes) < 2:
                continue
            # The route may reach its entry across the runway itself: the
            # graph prices runway segments, it does not forbid them, and a
            # far-side exit makes the short way the one through the strip.
            # The hold is then before the FIRST step onto the pavement --
            # walked back from where the route touches the runway, never
            # from the route's end: ending the taxi past the pavement is an
            # aeroplane on the runway without a clearance.
            first_on = len(nodes) - 1
            first_foreign = None
            for position, node in enumerate(nodes):
                along_node, across = self.runway_frame(
                    *self.xy[node], threshold, heading)
                if node in self.runway_nodes \
                        and abs(across) >= HOLD_OFF_CENTRELINE_M \
                        and first_foreign is None \
                        and self._down_the_link(node, threshold, heading) \
                        is None:
                    # A runway node away from the departure runway's own
                    # corridor, whose marked edges never reach this strip,
                    # belongs to a crossing runway. It must not end the
                    # taxi route as though the destination strip had been
                    # reached, but an entry whose only holding point is
                    # still before it is not usable as a normal departure
                    # entry: after the crossing the aeroplane would already
                    # be committed onto the crossing runway with nowhere
                    # legal to stop short of its own runway. Nodes whose
                    # marked edges do reach this strip are its connectors;
                    # apt.dat marks those as runway segments too.
                    first_foreign = position
                if abs(across) < HOLD_OFF_CENTRELINE_M \
                        and -50.0 <= along_node <= length_m + 50.0:
                    # The corridor test alone is not "on the runway": a
                    # taxiway passing under the extended centreline far
                    # short of the strip (LEMD's A12 crosses it 1.3 km
                    # before the 36L threshold) sits inside it without a
                    # metre of pavement. The strip's own span bounds it.
                    first_on = position
                    break
            # Walk back from the runway to the last node far enough off the
            # centreline to wait at. Everything after it is the line-up.
            hold_at = None
            for position in range(first_on - 1, -1, -1):
                _, across = self.runway_frame(*self.xy[nodes[position]],
                                              threshold, heading)
                if abs(across) >= HOLD_OFF_CENTRELINE_M:
                    hold_at = position
                    break
            if hold_at is None or hold_at == 0 and stand is not None:
                continue
            if first_foreign is not None and hold_at < first_foreign:
                continue
            out = nodes[:hold_at + 1]
            onto = nodes[hold_at:]
            # The entry's price is the whole drive: taxi at taxi pace to
            # the hold, then the strip it commits to -- the pavement leg,
            # the drive back to the threshold from wherever it enters,
            # and the turn-round at the end -- all at backtrack pace.
            cost = (self._metres(out) / TAXI_MS
                    + (self._metres(onto) + along + PAST_ENTRY_M)
                    / BACKTRACK_MS
                    + TURN_S)
            options.append((cost, out, onto, along, entry,
                            first_on - hold_at))
            if best is None or cost < best[0]:
                best = options[-1]
        if best is None:
            return None
        picked = best
        if prefer_intersection:
            intersections = [opt for opt in options
                             if opt[3] > INTERSECTION_M]
            if intersections:
                picked = random.choice(intersections)
        _cost, out, onto, along, entry, first_idx = picked
        # Line up pointing down the runway a little past the entry, on
        # the centreline, rather than stopping sideways across it.
        ex, ez = self.xy[entry]
        rad = math.radians(heading)
        lined = (threshold[0] + (along + PAST_ENTRY_M) * math.sin(rad),
                 threshold[1] + (along + PAST_ENTRY_M) * math.cos(rad))
        taxi_out = self._taxiing(out, start_xy if stand is None else None,
                                 push=stand is not None)
        line_up = self._taxiing(onto, None, extra=lined, face=heading)
        # An intersection departure's two facts, and they are NOT the
        # same place (atc.taxi.TaxiPlan.intersection):
        #  * the taxiway it joins on -- the edge into the first
        #    on-pavement node, because a labeled connector past the hold
        #    is a different name from the taxiway the hold sits on, and
        #    where the route cut across the strip to get here, it is
        #    where it stepped on, not the priced ``entry``;
        #  * the runway it rolls with -- measured from where it lines
        #    up, ``along`` past the entry, not from wherever it touched
        #    the pavement: a route that enters far out and runs back
        #    has the whole runway again at the line-up.
        line_up.entry_name = ""
        if 0 < first_idx < len(onto):
            # The name an intersection departure is called by belongs to
            # the connector that ends ON the pavement -- the edge into
            # the first runway node. The first node inside the hold-off
            # corridor can be an unlabeled leg of that same connector
            # (the corridor is wider than the strip), and naming that
            # leg names nothing the tower or the chart would know.
            first_rwy = first_idx
            for position in range(first_idx, len(onto)):
                if onto[position] in self.runway_nodes:
                    first_rwy = position
                    break
            a, b = onto[first_rwy - 1], onto[first_rwy]
            for other, _metres, runway, label in self.edges.get(a, ()):
                if other == b and label and not runway:
                    line_up.entry_name = label
                    break
            if not line_up.entry_name:
                # The edge onto the pavement is the marked link itself:
                # where it carries no taxiway name (apt.dat remarks it
                # "runway"), the name the departure is called by is the
                # taxiway that feeds the bars.
                for _other, _metres, runway_edge, label in \
                        self.edges.get(a, ()):
                    if not runway_edge and label:
                        line_up.entry_name = label
                        break
        elif first_idx == 0:
            # Held at the entry already: the taxiway the junction itself
            # sits on is the name the departure is called by.
            for _other, _metres, runway_edge, label in \
                    self.edges.get(entry, ()):
                if not runway_edge and label:
                    line_up.entry_name = label
                    break
        line_up.entry_raw_along_m = max(0.0, along)
        line_up.entry_along_m = max(0.0, along + PAST_ENTRY_M)
        return taxi_out, line_up

    def _metres(self, nodes: list[object]) -> float:
        """Ground length of a node sequence in the layout's metres."""
        pairs = zip(nodes, nodes[1:], strict=False)
        return sum(math.dist(self.xy[a], self.xy[b])
                   for a, b in pairs if a in self.xy and b in self.xy)

    def vacate(self, x: float, z: float, heading: float,
               threshold: tuple[float, float], runway_heading: float,
               length_m: float, stand: Stand,
               avoid: set[object] | None = None,
               closed: set[tuple[object, object]] | None = None,
               behind_first: bool = False,
               max_exit_m: float | None = None
               ) -> Taxiing | None:
        """Off the runway at the first exit ahead, and on to a stand.

        Exits beyond ``max_exit_m`` -- or beyond ``length_m`` when no
        separate cap is given -- are not legal: a LAHSO arrival clearing a
        protected crossing must not be routed off at an exit past it.
        """
        along_here, _ = self.runway_frame(x, z, threshold, runway_heading)
        cap = length_m if max_exit_m is None else min(length_m, max_exit_m)
        entries = self.entries(threshold, runway_heading, length_m,
                               max_along_m=cap)
        ahead = [(along, node) for along, node in entries
                 if along >= along_here + 20.0]
        # The first one ahead, or -- at the end of the runway -- the last one
        # behind, which is a turn round and a backtrack. ``behind_first``
        # asks for that order the other way round: with the runway blocked
        # ahead, the exit to take is the nearest one already passed.
        behind = sorted([item for item in entries if item not in ahead],
                        key=lambda item: -item[0])
        order = (behind + ahead) if behind_first else (ahead + behind)
        goal = ("k", stand.index)
        for _along, exit_node in order:
            nodes = (self.route(exit_node, goal, avoid, closed=closed)
                     if closed else self.route(exit_node, goal, avoid))
            if len(nodes) < 2:
                continue
            taxi = self._taxiing(nodes, (x, z))
            # The first point properly off the runway is where it waits, if
            # it has to, for the way ahead to be clear.
            for position, node in enumerate(taxi.nodes):
                if node is None or node in self.runway_nodes:
                    continue
                _, across = self.runway_frame(*self.xy[node], threshold,
                                              runway_heading)
                if abs(across) >= HOLD_OFF_CENTRELINE_M:
                    taxi.hold_at = position
                    break
            return taxi
        return None

    def to_stand(self, x: float, z: float, stand: Stand,
                 avoid: set[object] | None = None,
                 closed: set[tuple[object, object]] | None = None,
                 start_node: object | None = None
                 ) -> Taxiing | None:
        start = start_node if start_node is not None else self.nearest_node(x, z)
        if start is None or (avoid and start in avoid):
            # The nearest node is on ground that is being kept out of:
            # the route begins on the next nearest that is not.
            candidates = [node for node in self.xy
                          if node[0] == "p" and node in self.edges
                          and node not in self.runway_nodes
                          and (not avoid or node not in avoid)]
            if not candidates:
                return None
            start = min(candidates, key=lambda n: math.dist(
                self.xy[n], (x, z)))
        nodes = self.route(start, ("k", stand.index), avoid,
                           closed=closed)
        if len(nodes) < 2:
            return None
        return self._taxiing(nodes, (x, z))

    def _taxiing(self, nodes: list[object],
                 start_xy: tuple[float, float] | None, *, push: bool = False,
                 extra: tuple[float, float] | None = None,
                 face: float | None = None) -> Taxiing:
        points = [self.xy[node] for node in nodes]
        node_list: list[object] = list(nodes)
        if start_xy is not None:
            points.insert(0, start_xy)
            node_list.insert(0, None)
        if extra is not None:
            points.append(extra)
            node_list.append(None)
        return Taxiing(points=points, nodes=node_list, push=2 if push else 0,
                       face=face, names=self.names_along(list(nodes)))

    def degree(self, node: object) -> int:
        return len(self.edges.get(node, ()))


def ahead(taxi: Taxiing, x: float, z: float,
          distance: float, step: float = 5.0) -> list[tuple[float, float]]:
    """Points along the rest of the route, every ``step`` metres, as far as
    ``distance`` -- the corridor a taxiing aeroplane is about to use."""
    found = [(x, z)]
    covered = 0.0
    px, pz = x, z
    for position in range(taxi.index, len(taxi.points)):
        tx, tz = taxi.points[position]
        gap = math.hypot(tx - px, tz - pz)
        walked = 0.0
        while walked + step <= gap and covered + step <= distance:
            walked += step
            covered += step
            found.append((px + (tx - px) * walked / gap,
                          pz + (tz - pz) * walked / gap))
        covered += gap - walked
        if covered >= distance:
            break
        px, pz = tx, tz
        found.append((px, pz))
    return found


def _allowed(taxi: Taxiing, x: float, z: float, brake: float) -> float:
    """The fastest it may go here and still make every corner ahead, and
    stop at the end, braking at ``brake``."""
    pushing = taxi.index < taxi.push
    best = PUSH_MS if pushing else TAXI_MS
    px, pz = x, z
    covered = 0.0
    previous = None
    end = len(taxi.points)
    if (taxi.hold_at is not None and not taxi.cleared
            and taxi.index <= taxi.hold_at):
        # An arrival may have to wait clear of the runway (see hold_at):
        # it comes to that point as to the end of its route.
        end = taxi.hold_at + 1
    for position in range(taxi.index, end):
        tx, tz = taxi.points[position]
        gap = math.hypot(tx - px, tz - pz)
        if gap < 0.01:
            continue
        leg = _heading(tx - px, tz - pz)
        if previous is not None:
            turn = _turn(previous[0], leg)
            if taxi.push and position == taxi.push:
                corner = 0.0            # the push ends: stop, then forwards
            elif turn > SHARP_DEG:
                corner = SHARP_MS
            elif turn > TURN_DEG:
                corner = TURN_MS
            else:
                corner = None
            if corner is not None:
                best = min(best, math.sqrt(corner * corner
                                           + 2.0 * brake * previous[1]))
        covered += gap
        previous = (leg, covered)
        if covered > _LOOK_M:
            break
        px, pz = tx, tz
    else:
        # The route ends within reach: arrive at a creep, not at speed.
        if previous is not None:
            best = min(best, max(0.6, math.sqrt(2.0 * brake * previous[1])))
    return best


def advance(taxi: Taxiing, x: float, z: float, heading: float,
            elapsed: float, stop: bool = False
            ) -> tuple[float, float, float, float]:
    """Move along a route for ``elapsed`` seconds.

    Returns the new position, heading and speed in metres a second. The
    speed is carried on the route from one call to the next and changes at
    an aeroplane's rate: it accelerates on a straight, brakes in time for a
    corner ahead -- the sharper the corner, the slower -- and creeps to the
    end of the route. ``stop`` brakes it firmly to a stop where it is going,
    for traffic suddenly ahead.
    """
    if taxi.speed < 0.0:
        taxi.speed = 0.0
    remaining = elapsed
    while remaining > 1e-9 and not taxi.done:
        tx, tz = taxi.points[taxi.index]
        dx, dz = tx - x, tz - z
        gap = math.hypot(dx, dz)
        if gap < 0.01:
            taxi.index += 1
            continue
        pushing = taxi.index < taxi.push
        dt = min(_SLICE_S, remaining)
        if stop:
            wanted = 0.0
            brake = BRAKE_HARD_MS2
        else:
            wanted = _allowed(taxi, x, z, TAXI_BRAKE_MS2)
            brake = TAXI_BRAKE_MS2
        accel = PUSH_ACCEL_MS2 if pushing else TAXI_ACCEL_MS2
        if wanted > taxi.speed:
            taxi.speed = min(wanted, taxi.speed + accel * dt)
        else:
            taxi.speed = max(wanted, taxi.speed - brake * dt)
        if taxi.speed <= 0.0:
            taxi.speed = 0.0
            break
        step = taxi.speed * dt
        if step >= gap:
            x, z = tx, tz
            remaining -= max(gap / taxi.speed, 1e-6)
            taxi.index += 1
        else:
            x, z = x + dx / gap * step, z + dz / gap * step
            remaining -= dt
        # Pushing back, the nose points away from the way it is going.
        moving = _heading(dx, dz)
        heading = (moving + 180.0) % 360.0 if pushing else moving
    if taxi.done:
        taxi.speed = 0.0
        if taxi.face is not None:
            heading = taxi.face
    return x, z, heading, taxi.speed


__all__ = ["GroundLayout", "Stand", "Taxiing", "advance", "PATH_TAXI",
           "PATH_RUNWAY", "PATH_PARKING", "PATH_PATH", "PATH_VEHICLE_LANE",
           "PATH_ROAD"]
