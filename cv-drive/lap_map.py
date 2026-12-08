"""Lap map for position-based speed: where the car is along the lap, and how fast it may go there.

Built from a run log of consecutive laps (GET /api/drive/log, with the a/b encoder and yr yaw
fields): lap position 0 is the start of the shortcut turn, the lap length is the encoder distance
between two shortcut turns, and the profile holds the curvature (yaw rate / wheel speed) per bin.
On the car, the position is the encoder distance since the last landmark and is re-synced at
landmarks: the shortcut turn, the start of the downhill and of the climb (unique per lap), and the
two figure-8 crossings (only when within LANDMARK_TOLERANCE of where the map expects them).

2026-11-02 two-lap log at PWM 95: lap 243.0k ticks / 130.5 s; the landmarks of the two laps agreed
within ±2k ticks; the gyro accumulated 729° per lap (the track turns twice).

    python3 lap_map.py build <run log json> <output lap-map.json>
"""
import json
import math
import sys

BIN = 1000                 # ticks per profile bin
SMOOTH = 2                 # bins either side averaged for the curvature
LANDMARK_TOLERANCE = 6000  # ticks between a crossing and its mapped position for it to count
# lap-map.json crossings 118070 / 170974 → 120000 / 169200 (2026-11-18 07:5x): in the 11/18 runs where they synced the
# position read a median ~120.0k (119.5-120.7k) and ~169.2k (168.7-169.9k) at the hold's start, so each sync threw it
# back ~2k at crossing 1 (T03 then came 2.5-2.9k late: 061145Z, 073759Z, fast and wide) and on ~1.5k at crossing 2,
# while runs where they did not fire kept it within ~1k.
# One figure-8 pass can start the crossing hold twice (2026-11-02: at 117.3k and again at 125.3k);
# only the first start of a pass is a landmark, and a re-start 7-8k later falls outside the tolerance.
PASS_GAP = 12000
# The IMU also reports short 'up' spells away from the ramp (2026-11-02 lap 1 at 78k), so the
# climb and descent only re-sync near their mapped place; the shortcut turn (already gated on
# level ground after a climb) always does. Speed control waits for one accepted landmark.
SLOPE_TOLERANCE = 20000
# The platform's crest (development_drive CREST_SYNC): accepted up to this far from the mapped one (the two slipped
# climbs read +4.5k / +7k)
CREST_TOLERANCE = 9000
# LATE_SIGHTING (2026-11-23, the user: T01/T03 good or bad from every start position): lane_cv's crossing-1 hold starts
# at one of two points. Mostly the encoder position is 0.9-2.7k short of the mapped 120000 when it does (sync jumps it
# forward), and T03's feed and braking are tuned to the position that leaves (T03 heading sync +1.1…+2.2k). In 7 of 33
# laps (11/23) it started later, the encoder already +0.3…+1.2k past 120000; the sync pulled it back, T03's map came
# ~2.5k ticks later (heading sync −0.1…+0.5k), the car turned in late and sat on the outer line (20-34 saturated
# frames against 0-18). Correlation of the two −0.87. lap-map "late_sightings": a crossing event that comes when the
# position is already past "at"+"after" sets "at"+"shift" instead (the late sightings' median delay).
# The curvature knows nothing about slopes: around them the target never exceeds the speed driven
# when mapping, from KEEP_BEFORE_CLIMB before the climb to its crest (KEEP_AFTER_CLIMB; on the slope
# itself the map is not used) and from the descent to the bend at the foot of the downhill
# (KEEP_AFTER_DESCENT). Until 2026-11-03 one zone ran from 8k before the climb to 15k after the
# descent: the straight platform (232-243k), the straight shortcut lane and the curve after the
# downhill went at the mapping lap's 1235-2130 tick/s (99.8 s run; the user: slow from the climb to
# the descent, and the car only sped up halfway round the curve after it, from 34k). The downhill
# ends in a sharp bend (full lock at 25.6-26.9k in all three runs, +20° in 1.2k ticks, which the ±2k
# curvature spreads out to 3000 tick/s); after it the curve allows map speed. Zone limits apply only
# inside the zone (not spread over ±HOLD_BINS), so the car accelerates as soon as it leaves one.
KEEP_BEFORE_CLIMB = 8000
KEEP_AFTER_CLIMB = 10000
KEEP_AFTER_DESCENT = 10500
# KEEP_CLIMB_SCALE (2026-11-18 04:52, 045230Z 64.92 s; the user: T05-T09 the best line so far, but the bend before the
# climb is slow): from 213.7k to the climb the zone held the mapping lap's 1589-2254 tick/s (218-221k: 1681, 1589,
# 1602, 1608) where the curvature at 1.58 allows ~2600-3000; T09 entered at 1672-2249 in the last two runs. The climb's
# zone now allows its mapped speed × this (1589 → 1986, 1891 → 2364); the curvature limit still applies.
KEEP_CLIMB_SCALE = 1.25
# The bend at the downhill's foot at the mapping lap's 1235-1266 tick/s: entered at 1600-1700 it read as
# overspeed, braking left 29-41 PWM against the full-lock drag and the car crawled (542-711 tick/s, the bend
# taking 1.9-2.0 s; 1.7 s at 75-84 PWM and about 1100 tick/s before). The downhill's zone has this floor.
KEEP_FLOOR_AFTER_DESCENT = 1500
# 2026-11-20 (121617Z, the user: no pause on the downhill, full speed down and into the bend): the car was braked from
# ~4900 to the 4000 descent_speed over the slope's last 1.5k with reverse PWM −53…−80 and reached 3089-3730 at the foot
# before going back to full throttle; descent_speed is now 4800 (drive-settings.json; vehicle.py / the page allow 6000),
# which changes the targets only at 22.0-26.75k.
# 2026-11-04 (the user: one speed from the downhill into the bend): with descent_speed set, the zone's floor is
# that speed, so the map takes the bend over at the speed the slope came down at.
# Out of the bend the floor rises (2026-11-04 05:32, 4600/1.60; the user: still a pause after the downhill). The car
# left the bend's full lock at 2000-2050 tick/s with the slope's last metres behind it, but the zone asked 1500 up to
# its end (+10.5k): the PWM fell to 47-57, the car sank to 1686, and only then the target jumped to the curve's 4163
# and the PWM to 231-241 (the same in the runs before). From BEND_EXIT past the descent landmark the floor is
# √(floor² + 2·BEND_EXIT_ACCEL·distance), at the car's exact position: 1984 at 26.5k, 2158 at 26.74k, 2291 at the end.
BEND_EXIT = 9500
BEND_EXIT_ACCEL = 1500
# The shortcut turn (PWM 95 at full lock) comes out wider the faster it starts, towards the side of the
# shortcut lane the car went over on 2026-11-03 13:19: around the junction the target is at most
# junction_speed (the drive passes it; the turns that came out well started at ~2075 tick/s).
JUNCTION_ZONE = (-1000, 1000)  # (-1000, 3000) until 2026-11-18 (development_drive JUNCTION_SPEED 2600 comment)
# The descent's crest (until 2026-11-05: from DESCENT_LEAD 600 before the descent landmark the target was at most
# descent_speed, so the car braked from the shortcut lane's ~4100 to 2900 before the crest; the user: still too
# conservative, others go over it without slowing, and the bend at the foot is at its limit at 2900). The crest now
# carries CREST_SPEED, from CREST_LEAD before the landmark (the straight 12-16k bins allow 4755-5000 by their
# curvature: without the cap the car would speed up there only to brake again), and the slope does the braking,
# evenly: the target falls from CREST_SPEED at the landmark to descent_speed at SLOPE_SETTLE past it,
# v² = CREST_SPEED² − (CREST_SPEED² − descent_speed²)·offset/SLOPE_SETTLE (4000 → 2900: 506 tick/s², 3533 at 3.75k),
# then descent_speed into the bend (development_drive BEND_AT = 9000).
# SLOPE_HOLD (2026-11-06, 071001Z-named run; the user: the descent can be faster): with the even profile the brake
# overshot to 3000 by 4k past the crest (target ~3460) and the car then rolled at 3000-3100 to the bend, 2.8 s from the
# crest to the bend. The slope can brake at ~4500 tick/s² (brake_pwm 90, SLOPE_PWM_ACCEL 72), so the target now holds
# CREST_SPEED for SLOPE_HOLD past the landmark and only then falls, to descent_speed at SLOPE_SETTLE as before
# (4000 → 2900 over 4.5k: 843 tick/s², PWM ~ −40; the firmware's forward-to-reverse ramp costs ~0.25 s, hence the
# hold ends 1k before the ideal). Estimated 2.8 → ~2.55 s to the bend; the bend's entry speed is unchanged.
# SPEED_OFFSET (lap-map.json corner "speed_offset", 2026-11-18; the user: after T04 the car sat on the straight a long
# time before it sped up): through the 200° T03-T04 turn the car's lap position falls behind the map — in five runs
# (11/06 064323Z, 11/18 040801Z-045230Z) the heading settled at 156.3-157.9k, the map's at ~160-161k, while the start
# of the turn agreed (142.6-145.3k against ~143-144k). The speed limit stayed at T04's 3060 until 160.9k and only rose
# to 5000 at 164k (045230Z: 1.5 s at 3060-3270 with the steering already straight from 156.5k).
# 4000 → 5000 (2026-11-18 05:5x; the user: never mind the limit, going off is fine, we have not reached it yet). With
# descent_speed 4000 (055619Z: the bend taken at 3727, min 3220, correction up to 98) the slope now holds 5000 to
# SLOPE_HOLD and brakes to 4000 by SLOPE_SETTLE (3000 tick/s² over 1.5k); the shortcut lane is capped at 5000 too.
# At the target the crest to 9k past it takes ~1.9 s against 2.25 s at 4000.
CREST_SPEED = 5000
CREST_LEAD = 5000
# 2026-11-18 (the user: T10-T11 still has time in it, others take the descent without slowing): in 051642Z (61.31 s)
# the crest-to-bend took 3.09 s, 045953Z 3.11 s; the brake (−20…−48 PWM the whole way down, so no direction change)
# took the car from 4118 at 18.5k to ~3100 by 20.3k, 350 under the even profile, and it rolled at 3100-2770 to the
# bend. The bend itself stays at descent_speed (full lock, correction 72-90 at 2260-2900: its limit), so the descent
# now holds the crest's speed to SLOPE_HOLD and brakes late: 4000 → 2900 over 1.5k (2530 tick/s², ~35 PWM of the
# ~4300 tick/s² the slope brake has beyond holding), reaching 2900 at 8.0k (24.4k), 1k before the bend (BEND_AT 9k).
# At the target the crest to 9k past it takes ~2.4 s against ~2.8 s with the even profile.
SLOPE_HOLD = 6500  # 0 until 2026-11-18: the even profile of the 63.654-64.525 s laps (3000 on 11-06, never driven)
SLOPE_SETTLE = 8000  # 7500 until 2026-11-18
# Curvature from the mapped gyro heading (2026-11-03): the steering spread of the mapping lap also
# marked the car's own wobble as "busy" and held the 160-195k straight (heading within ±5°, with
# crossing 2 in it) at mapping speed. The heading change over ±GEO_BINS bins is the road itself;
# the yaw-rate curvature and the busy cap are no longer used for the target.
GEO_BINS = 2
# (kept for reference) Busy steering: the S-bends around crossing 2 hardly turn the car (|yaw| 5-16°/s), so the
# curvature allows the straight speed, but at 2400-2640 tick/s the steering loop swung ±40°/s
# there (2026-11-02, yaw wobble sd 10-16 against 4-5 when mapped at ~1800; straights went only
# from 2-4 to 4.5-5). Where the steering command varied by more than BUSY_SD (sd over
# ±BUSY_BINS bins of the mapping lap; straights 6-13, steady corners 16-23, S-bends 20-38),
# the target stays at the mapped speed × map_corner.
BUSY_SD = 18
BUSY_BINS = 3
# Steady PWM → wheel speed is affine, not proportional: 1930 steady samples from four runs
# (PWM 80-130) fit speed = 35.8 × (PWM − 40.1). A proportional feed-forward set from PWM 95
# asked PWM 142 for 3000 tick/s, which gave 3500 (2026-11-02 run at 3000 / 1.15).
FEED_OFFSET = 40.
# Corner targets are the minimum over ±HOLD_BINS bins: bin-to-bin changes inside a corner made the
# car speed up and coast in turn (1717 → 1986 → 1776 tick/s in the 146-158k corner).
HOLD_BINS = 2
LOST_AFTER = 1.5           # position is dropped after this many times the longest landmark gap
CORNER_PERCENTILE = .9     # reference lateral acceleration: this percentile of the mapped lap


def _delta(value, reference):
    return ((value-reference+2**31) & 0xffffffff)-2**31


def build(entries):
    rows, prev, s = [], None, 0.
    for x in entries:
        if x.get("a") is None or x.get("b") is None:
            continue
        if prev is not None:
            s += (abs(_delta(x["a"], prev["a"]))+abs(_delta(x["b"], prev["b"])))/2
        rows.append(dict(x, s=s))
        prev = x
    turns = [r["s"] for i, r in enumerate(rows) if r.get("mode") == "shortcut"
             and (i == 0 or rows[i-1].get("mode") != "shortcut")]
    if len(turns) < 2:
        raise ValueError("the log needs two shortcut turns (one full lap between them)")
    start, end = turns[0], turns[1]
    lap = end-start
    laps = [(t, t+lap) for t in turns[:-1]] + [(turns[-1], turns[-1]+lap)]
    before = (start-lap, start)  # the partial lap driven before the first turn

    def edges(key, test):
        found = []
        for i, r in enumerate(rows):
            if test(r) and (i == 0 or not test(rows[i-1])):
                found.append(r["s"])
        return found

    passes = []
    for p in edges("cr", lambda r: bool(r.get("cr"))):
        if not passes or p-passes[-1] > PASS_GAP:
            passes.append(p)
    marks = dict(descent=edges("slope", lambda r: r.get("slope") == "down"),
                 climb=edges("slope", lambda r: r.get("slope") == "up"),
                 crossing=passes)
    first = {}
    for name, positions in marks.items():
        first[name] = sorted(((p-a) % lap) for a, _ in laps+[before] for p in positions if a <= p < a+lap)
    landmarks = dict(shortcut=[0.])
    # the downhill follows the shortcut; the climb is the last 'up' before the next shortcut turn
    landmarks["descent"] = [min(p for p in first["descent"] if p < .25*lap)]
    climbs = [p for p in first["climb"] if p > .75*lap]
    landmarks["climb"] = [sum(climbs)/len(climbs)]
    crossings = [p for p in first["crossing"] if .3*lap < p < .8*lap]
    groups = []
    for p in sorted(crossings):
        if groups and p-groups[-1][-1] < LANDMARK_TOLERANCE:
            groups[-1].append(p)
        else:
            groups.append([p])
    landmarks["crossing"] = [round(sum(g)/len(g)) for g in groups if len(g) >= 2]

    bins = int(lap//BIN)+1
    yaw, speed, pwm = [[] for _ in range(bins)], [[] for _ in range(bins)], [[] for _ in range(bins)]
    steer, head = [[] for _ in range(bins)], [[] for _ in range(bins)]
    h0 = next((r["hd"] for r in rows if start <= r["s"] and r.get("hd") is not None), None)
    for r in rows:
        if start <= r["s"] < end:
            steer[int((r["s"]-start)//BIN)].append(r["turn"])
            if r.get("hd") is not None and h0 is not None:
                head[int((r["s"]-start)//BIN)].append(r["hd"]-h0)  # gyro heading, deg from the lap start
    for r in rows:
        if start <= r["s"] < end and r.get("yr") is not None and r.get("speed"):
            k = int((r["s"]-start)//BIN)
            yaw[k].append(r["yr"]); speed[k].append(r["speed"]); pwm[k].append(r["pwm"])
    mean = lambda v: sum(v)/len(v) if v else None
    curv = []
    for k in range(bins):
        # |yaw| before averaging: an S-bend's left and right halves must not cancel (2026-11-02:
        # the signed mean read the S-bends around crossing 2 as straight, the map allowed 2600
        # there and the car wobbled at ±40°/s)
        ys = [abs(y) for j in range(k-SMOOTH, k+SMOOTH+1) for y in yaw[j % bins]]
        vs = [v for j in range(k-SMOOTH, k+SMOOTH+1) for v in speed[j % bins]]
        curv.append(mean(ys)/mean(vs) if ys and mean(vs) else 0.)  # degrees per tick
    busy = []
    for k in range(bins):
        v = [t for j in range(k-BUSY_BINS, k+BUSY_BINS+1) for t in steer[j % bins]]
        m = mean(v) if v else 0.
        busy.append(bool(v) and math.sqrt(sum((t-m)**2 for t in v)/len(v)) > BUSY_SD)
    heads = [mean(h) if h else None for h in head]
    for k in range(bins):  # fill gaps from the neighbours
        if heads[k] is None:
            heads[k] = next((heads[(k-j) % bins] for j in range(1, bins) if heads[(k-j) % bins] is not None), 0.)
    total = heads[-1]-heads[0]+(heads[-1]-heads[-2])  # heading gained over one lap (≈ 720°)

    def unwrapped(k):
        return heads[k % bins]+total*(k//bins)
    geo = [abs(unwrapped(k+GEO_BINS)-unwrapped(k-GEO_BINS))/(2*GEO_BINS*BIN) for k in range(bins)]
    lateral = sorted((mean(speed[k])**2*math.radians(geo[k])) for k in range(bins) if speed[k])
    a_ref = lateral[int(CORNER_PERCENTILE*(len(lateral)-1))]
    flat = [(p, v) for k in range(bins) for p, v in zip(pwm[k], speed[k]) if curv[k] < .002 and p > 0 and v > 500]
    feed = sum(p-FEED_OFFSET for p, _ in flat)/sum(v for _, v in flat)
    return dict(lap=round(lap), bin=BIN, landmarks=landmarks, lateral_ref=round(a_ref, 1),
                pwm_per_speed=round(feed, 5), pwm_offset=FEED_OFFSET, start=round((rows[0]["s"]-start) % lap),
                curvature=[round(c, 5) for c in geo], yaw_curvature=[round(c, 5) for c in curv], busy=busy,
                heading=[None if not h else round(mean(h), 1) for h in head],
                mapped_speed=[None if not v else round(mean(v)) for v in speed],
                source=dict(lap_start_ticks=round(start), laps=len(turns)-1))


class LapTracker:
    """Lap position from the encoders, re-synced at landmarks."""

    def __init__(self, data):
        self.data, self.lap = data, data["lap"]
        # the timing sensor is an extra landmark (camera, can be missed): the position has to last without it
        gaps = sorted(p for name, ps in data["landmarks"].items() if name != "sensor" for p in ps)
        self.longest = max(((b-a) % self.lap or self.lap) for a, b in zip(gaps, gaps[1:]+gaps[:1]))
        self.reset()

    def slope_speed(self, offset, descent_speed):
        """Target on the downhill `offset` ticks past its landmark (CREST_SPEED comment)."""
        crest = max(CREST_SPEED, descent_speed)
        x = min(SLOPE_SETTLE-SLOPE_HOLD, max(0., offset-SLOPE_HOLD))  # SLOPE_HOLD: the crest's speed first
        return math.sqrt(crest**2-(crest**2-descent_speed**2)*x/(SLOPE_SETTLE-SLOPE_HOLD))

    def slope_decel(self, offset, descent_speed):
        """How fast slope_speed falls there (tick/s²; 0 at the crest and from SLOPE_SETTLE on)."""
        crest = max(CREST_SPEED, descent_speed)
        return (crest**2-descent_speed**2)/(2*(SLOPE_SETTLE-SLOPE_HOLD)) if SLOPE_HOLD <= offset < SLOPE_SETTLE else 0.

    def reset(self, assume_start=True):
        self.pos = float(self.data["start"]) if assume_start else None
        self.since = 0.     # ticks since the last landmark (or the run start)
        self.at = None      # encoder (a, b) of the previous update
        self.synced = None  # name of the last landmark
        self.confirmed = False  # a landmark has agreed with the position in this run

    def _off(self, p):
        return abs(((p-self.pos+self.lap/2) % self.lap)-self.lap/2)

    def _nearest(self, name):
        if self.pos is None:
            return None
        return min(self.data["landmarks"].get(name, []), key=self._off, default=None)

    def update(self, here, events=()):
        """here: encoder (a, b); events: landmark names that start this step. Returns the position."""
        if self.at is not None:
            da, db = _delta(here[0], self.at[0]), _delta(here[1], self.at[1])
            step = (abs(da)+abs(db))/2
            self.since += step
            if self.pos is not None:
                # ROLL_BACK (2026-11-23): stopped on the ramp the car rolled back (−1000 tick/s) and that counted as
                # forward travel; both wheels turning back now move the position back
                self.pos = (self.pos+(-step if da+db < 0 else step)) % self.lap
        self.at = here
        for name in events:
            mapped = self.data["landmarks"].get(name, [])
            if not mapped:
                continue
            p = self._nearest(name) if self.pos is not None else mapped[0]
            if name == "crossing" and (self.pos is None or self._off(p) > LANDMARK_TOLERANCE):
                continue  # unknown position, or not a mapped crossing (the platform's dashes)
            if name == "crossing" and self.synced == "crossing" and self.since < PASS_GAP:
                continue  # the same pass starting its hold again (2026-11-03: 3.8k later, pulled back)
            if name == "crossing" and self.pos is not None:
                for item in self.data.get("late_sightings", []):  # LATE_SIGHTING
                    ahead = ((self.pos-item["at"]+self.lap/2) % self.lap)-self.lap/2
                    if item["name"] == name and item["at"] == p and ahead > item["after"]:
                        p = (p+item["shift"]) % self.lap
            if name == "crest" and self.pos is not None and self._off(p) > CREST_TOLERANCE:
                continue  # CREST_TOLERANCE: a climb-to-top step far from the mapped crest
            if name in ("climb", "descent") and self.pos is not None and self._off(p) > SLOPE_TOLERANCE:
                continue  # an 'up'/'down' spell elsewhere on the lap
            self.pos, self.since, self.synced, self.confirmed = float(p), 0., name, True
        if self.since > LOST_AFTER*self.longest:
            self.pos, self.confirmed = None, False  # too far without a landmark to trust the position
        return self.pos

    def yaw_rate(self, pos, speed):
        """Yaw rate (°/s, right positive) the mapped road asks for at pos and speed, or None."""
        values = self.data.get("heading")
        if not values or None in values:
            return None
        n, size = len(values), self.data["bin"]
        total = values[-1]-values[0]+(values[-1]-values[-2])  # heading gained over one lap

        def unwrapped(k):
            return values[k % n]+total*(k//n)
        k = int(pos//size)
        return (unwrapped(k+GEO_BINS)-unwrapped(k-GEO_BINS))/(2*GEO_BINS*size)*speed

    def heading(self, pos):
        """Mapped gyro heading (deg from the lap start) at pos, or None."""
        values = self.data.get("heading")
        return None if not values else values[int(pos//self.data["bin"]) % len(values)]

    def target(self, pos, straight, corner_scale, decel, descent_speed=0, junction_speed=0):
        """Target wheel speed at pos: corner limit from the curvature, braking ahead for the next corner."""
        d = self.data
        a = d["lateral_ref"]*corner_scale**2
        bins, size, marks = len(d["curvature"]), d["bin"], d["landmarks"]
        keep = ([(c-KEEP_BEFORE_CLIMB, c+KEEP_AFTER_CLIMB, 0., None) for c in marks.get("climb", [])]
                + [(s, s+KEEP_AFTER_DESCENT, max(KEEP_FLOOR_AFTER_DESCENT, descent_speed), s+BEND_EXIT)
                   for s in marks.get("descent", [])])  # the bend at the downhill's speed (development_drive BEND_AT)
        caps = ([(s-CREST_LEAD, s, max(CREST_SPEED, descent_speed)) for s in marks.get("descent", [])]
                if descent_speed else [])
        if junction_speed:
            caps += [(j+JUNCTION_ZONE[0], j+JUNCTION_ZONE[1], junction_speed) for j in marks.get("shortcut", [])]
        # MAP_CAPS (2026-11-20, 110403Z): lap-map.json "caps" [{"from", "to", "speed"}] hold the target at most that
        # speed there (out of tunnel 2 the target went to 5000 for 2k, the car reached T06 at ~4990 with the wheel at
        # full lock and no yaw, then bit at ~4500 and turned 68-90°/s, past the line)
        # ("crossing 1", 117-134k at 6000: with ZONE_FULL the car went through crossing 1 and the island after it at
        # 6560-6630; 115857Z held the crossing to 138.6k with the yaw at ±34-37°/s and the user stopped it)
        # ("T04 exit", 158-164k at 4700: 120852Z lap 2 left T04 wide with only the right line seen (correction ~0, the
        # wheel at 15-27), the left line came across the bumper at 160.8k (+61/+85), the car turned right at ~5100-5300
        # where steer_ref leaves ~38 % of the steering, headed for the right line and could not be brought back (−30…−35):
        # off the track onto the descent ramp. All laps rode this straight at −30…−45 against 4983-5000 targets.)
        caps += [(c["from"], c["to"], c["speed"]) for c in d.get("caps", [])]

        def inside(p, lo, hi):
            return (p-lo) % self.lap <= (hi-lo) % self.lap

        # Per-corner strategy (lap-map.json "corners"): each corner's lateral limit uses its own scale on
        # top of corner_scale, so a corner with steering to spare can go faster than one at full lock.
        scales = [(c["from"], c["to"], c["scale"]) for c in d.get("corners", []) if c.get("scale")]
        # "speed_offset" (SPEED_OFFSET): inside such a corner, and that far before it, the speed limit reads the
        # curvature that many ticks further on
        # ("speed_offset_from": where the shift starts instead, e.g. only out of the corner)
        shifts = [(c.get("speed_offset_from", c["from"]-c["speed_offset"]), c["to"], c["speed_offset"])
                  for c in d.get("corners", []) if c.get("speed_offset")]

        # STRAIGHT_ZONES (2026-11-20, 095555Z 54.56-54.85 s: 24.5-24.9 s of each lap at the 5000 cap with the PWM at
        # ~180 of 255): lap-map.json "straights" [{"from", "to", "speed"}] raise the straight speed on open ground
        # straights only; crossing 2 → tunnel 2 and the elevated section keep the old straight speed.
        # ZONE_DECEL (101751Z 52.92-53.86 s, "not smooth"): zones that ended 3k early had the car lift (PWM 103), take
        # the power back at 5000 (PWM 180) for ~3-5k and lift again for the corner. A zone now runs to the corner
        # and its braking is planned at its own "decel" (coasting from 5500: ~800-1150 tick/s², not map_decel 1500),
        # one lift from 5500 down to the old target at the corner's start; from there on the targets are as before.
        # ZONE_FULL (2026-11-20, the user: more full throttle; 112946Z PWM ≥ 250 only 1.8 % of the lap, ~205 on the
        # straights held at 5500): at PWM 255 the car gained only ~1333 / 733 / 400 tick/s² at 4500 / 5000 / 5500 (top
        # ~6000-6200) and lost ~500 tick/s² coasting from ~5500, so the zones are "speed" 6500 (full throttle to the
        # lift) and "decel" 500 (the lift ~30k before T03 / ~23k before T01 to reach the same entry speed). A model with
        # those rates: T02→T03 7.66 → 7.27 s, T12→T01 6.26 → 5.95 s, full throttle ~70 % of each.
        zones = [(z["from"], z["to"], max(straight, z["speed"]), z.get("decel", decel))
                 for z in d.get("straights", []) if straight]
        # ZONE_FLAT (2026-11-20): a zone with "flat": true ignores the mapped curvature (the shortcut lane read −5…−6°
        # per 1000 ticks at 7-11k where the gyro, the car on the centre dash, turned −1.4…+0.4: the map's own error)
        flats = [(z["from"], z["to"]) for z in d.get("straights", []) if straight and z.get("flat")]

        def corner(k):
            p = (k % bins)*size
            shift = next((so for lo, hi, so in shifts if inside(p, lo, hi)), 0)
            c = math.radians(d["curvature"][(k+round(shift/size)) % bins])
            s = next((sc for lo, hi, sc in scales if inside((k % bins)*size, lo, hi)), 1.)
            top = next((zs for lo, hi, zs, _ in zones if inside(p, lo, hi)), straight)  # STRAIGHT_ZONES
            if any(inside(p, lo, hi) for lo, hi in flats):
                c = 0.  # ZONE_FLAT
            v = top if c <= 0 else min(top, math.sqrt(a*s*s/c))
            if d.get("busy_cap") and d.get("busy", [False]*bins)[k % bins]:
                v = min(v, (d["mapped_speed"][k % bins] or v)*corner_scale)
            return v

        def limit(k, at=None):
            v = min(corner(k+j) for j in range(-HOLD_BINS, HOLD_BINS+1))
            p = (k % bins)*size
            for lo, hi, floor, rise in keep:
                q = p if at is None or rise is None else at  # the bend's exit uses the exact position
                if inside(q, lo, hi):
                    if rise is not None and descent_speed:  # the downhill's zone: its own falling target (CREST_SPEED)
                        floor = max(floor, self.slope_speed((q-lo) % self.lap, descent_speed))
                    if rise is not None and inside(q, rise, hi):
                        floor = math.sqrt(floor**2+2*BEND_EXIT_ACCEL*((q-rise) % self.lap))  # BEND_EXIT
                    mapped = d["mapped_speed"][k % bins] or v
                    if rise is None and floor == 0.:  # the climb's zone (KEEP_CLIMB_SCALE)
                        mapped *= KEEP_CLIMB_SCALE
                    v = min(v, max(mapped, floor))  # around the slopes: as mapped
            for lo, hi, cap in caps:
                if inside(p, lo, hi):
                    v = min(v, cap)
            return v

        here = int(pos//size)
        best = limit(here, pos)
        fastest = max([straight]+[zs for _, _, zs, _ in zones])  # STRAIGHT_ZONES
        softest = min([decel]+[zd for _, _, _, zd in zones])  # ZONE_DECEL
        reach = fastest**2/(2*max(1., softest))  # braking distance from the straight speed

        def braking(k):  # ZONE_DECEL: the deceleration planned over bin k
            p = (k % bins)*size
            return next((zd for lo, hi, _, zd in zones if inside(p, lo, hi)), decel)

        room = 0.  # 2 × Σ deceleration × distance from here to here+j
        for j in range(1, int(reach//size)+2):
            room += 2*braking(here+j-1)*size
            best = min(best, math.sqrt(limit(here+j)**2+room))
        return best


if __name__ == "__main__" and len(sys.argv) == 4 and sys.argv[1] == "build":
    data = build(json.load(open(sys.argv[2]))["entries"])
    with open(sys.argv[3], "w") as output:
        json.dump(data, output, indent=1)
        output.write("\n")
    print(json.dumps(dict(lap=data["lap"], landmarks=data["landmarks"], lateral_ref=data["lateral_ref"],
                          pwm_per_speed=data["pwm_per_speed"], start=data["start"])))
