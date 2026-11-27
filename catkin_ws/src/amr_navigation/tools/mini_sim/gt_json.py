"""
Pure helpers for the Unity Mini_Arena ground-truth JSON topics (std_msgs/String), no ROS imports:

/ground_truth/pallets       {"Mini_Pallet_A1_T1": [x, y, z, yaw_deg], ...}   map frame, z = base height
/ground_truth/fork_contacts {"stamp": s, "max_impulse": N*s, "active": [...], "<robot link>|<object>": starts, ...}
                            counts are cumulative contact starts since the player started.
"""
import fnmatch
import json
import math

# Contacts that fail a dock trial during insertion (fnmatch patterns on "<robot link>|<object>")
BAD_INSERT = ("*_fork_link|*Runner_*",    # fork hit a pallet runner / rack floor runner: missed the pocket
              "*|*LoadBox",               # anything on the load box
              "mast_link|*",              # mast against pallet / rack / shelf
              "fork_carriage_link|*",     # carriage against pallet / rack / shelf
              "*|*Post_*")                # rack posts
# Expected while lifting / carrying: the fork tops carry the deck
OK_LIFT = ("*_fork_link|*TopDeck",)

PUSH_POS = 0.003      # m: pallet moved more than this before the lift = pushed
PUSH_YAW = 1.0        # deg


def unity_key(location_entry):
    """locations_mini_arena.yaml entry -> /ground_truth/pallets key ("Pallets/Mini_Pallet_A1_T1" -> "Mini_Pallet_A1_T1")."""
    return str(location_entry["unity"]).split("/")[-1]


def parse_pallets(text):
    """JSON text -> {name: (x, y, z, yaw_deg)}."""
    return {k: tuple(float(v) for v in vals[:4]) for k, vals in json.loads(text).items()}


def parse_contacts(text):
    """JSON text -> dict(counts={pair: int}, max_impulse=float, active=[...], stamp=float)."""
    d = json.loads(text)
    return dict(counts={k: int(v) for k, v in d.items() if "|" in k},
                max_impulse=float(d.get("max_impulse", 0.0)),
                active=list(d.get("active", [])), stamp=float(d.get("stamp", 0.0)))


def new_contacts(before, after):
    """Contact starts added between two parse_contacts() counts dicts: {pair: n > 0}."""
    out = {}
    for pair, n in after.items():
        d = n - before.get(pair, 0)
        if d > 0:
            out[pair] = d
    return out


def matches(pair, patterns):
    return any(fnmatch.fnmatchcase(pair, p) for p in patterns)


def bad_contacts(new, phase="insert"):
    """Pairs among new_contacts() that fail the trial. insert: BAD_INSERT; lift: BAD_INSERT minus OK_LIFT."""
    bad = {p: n for p, n in new.items() if matches(p, BAD_INSERT)}
    if phase == "lift":
        bad = {p: n for p, n in bad.items() if not matches(p, OK_LIFT)}
    return bad


def pallet_delta(before, after):
    """(dx, dy, dz, dyaw_deg) between two (x, y, z, yaw_deg) poses, yaw wrapped to [-180, 180)."""
    dyaw = (after[3] - before[3] + 180.0) % 360.0 - 180.0
    return after[0] - before[0], after[1] - before[1], after[2] - before[2], dyaw


def pallet_pushed(delta, pos_tol=PUSH_POS, yaw_tol=PUSH_YAW):
    """True when the planar move exceeds pos_tol or the heading change exceeds yaw_tol (deg)."""
    return math.hypot(delta[0], delta[1]) > pos_tol or abs(delta[3]) > yaw_tol


def deposit_check(pallet, station, xy_tol=0.03, z_tol=0.01):
    """
    Picked pallet resting on the station? pallet = (x, y, z, yaw_deg) from /ground_truth/pallets, station = the
    locations entry (x, y, height = top). Returns (xy_err m, dz m, ok): centre within xy_tol of the station
    centre and base within z_tol of the station top.
    """
    xy = math.hypot(pallet[0] - float(station["x"]), pallet[1] - float(station["y"]))
    dz = pallet[2] - float(station["height"])
    return xy, dz, xy <= xy_tol and abs(dz) <= z_tol


INSERT_START = ">>> STARTING PALLET REVERSE DOCKING"            # docking.PalletDockingController.dock_reverse
INSERT_END = (">>> PALLET DOCK COMPLETE", ">>> PALLET DOCK FAILED")


class InsertionWindows:
    """
    Split a mission's contacts into insertion windows (rack pick and station deposit reverses) from the docking
    node's log lines. feed(text, counts) with every mission log line and the latest fork_contacts counts; close()
    at the end. Contacts inside a window are judged with the dock_trial insert rules (BAD_INSERT); the rest
    (driving, lifting, carrying on the deck) are only reported.
    """

    STATION_BAD = ("*|Mini_Station*",)     # forks / body on the station: at deposit height nothing may touch it

    def __init__(self, carried=None):
        """
        :param carried: /ground_truth/pallets key of the picked pallet. In the station deposit window (label
                        containing "station") its contacts with the robot are expected (it rides on the forks),
                        while any robot contact with Mini_Station is bad.
        """
        self.windows = []          # (label, before counts, after counts)
        self._open = None
        self.carried = carried

    def feed(self, text, counts):
        if counts is None:
            return
        if INSERT_START in text:
            if self._open is not None:                     # a window left open (retries gave up): close it here
                self.windows.append((self._open[0], self._open[1], dict(counts)))
            self._open = (text.split(INSERT_START, 1)[1].strip(": ").strip(), dict(counts))
        elif self._open is not None and any(m in text for m in INSERT_END):
            self.windows.append((self._open[0], self._open[1], dict(counts)))
            self._open = None

    def close(self, counts):
        if self._open is not None and counts is not None:
            self.windows.append((self._open[0], self._open[1], dict(counts)))
            self._open = None

    def new(self):
        """All contact starts inside insertion windows, summed."""
        out = {}
        for _, before, after in self.windows:
            for pair, n in new_contacts(before, after).items():
                out[pair] = out.get(pair, 0) + n
        return out

    def bad(self):
        """Bad contacts over all windows: rack windows with the dock_trial insert rules; the station deposit window
        with the same rules minus the carried pallet, plus any robot contact with the station."""
        out = {}
        for label, before, after in self.windows:
            new = new_contacts(before, after)
            if "station" in label.lower():
                if self.carried:
                    new = {p: n for p, n in new.items() if not p.split("|", 1)[1].startswith(self.carried + "/")}
                bad = {p: n for p, n in new.items() if matches(p, BAD_INSERT + self.STATION_BAD)}
            else:
                bad = bad_contacts(new, "insert")
            for p, n in bad.items():
                out[p] = out.get(p, 0) + n
        return out


def format_pairs(pairs):
    """{pair: n} -> "pair:n;pair:n" (CSV-safe, sorted), "" when empty."""
    return ";".join("%s:%d" % (p, n) for p, n in sorted(pairs.items()))
