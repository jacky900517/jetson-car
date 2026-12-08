"""Explicitly latched development control, independent of visual eligibility.

The operator starts/stops motion. Missing/stale vision holds the last steering
output; a run with no direction yet starts centred. UART/firmware fault handling
and bounded output values are inherited. This class never starts itself.
"""
from collections import deque
import math
from copy import deepcopy
import time

from autodrive import AutoDrive

# Climb compensation: PWM is duty, so a ramp slows the car until it stalls. When the
# measured wheel speed falls below climb_speed, PWM rises above the set value (never
# below it) up to climb_pwm. At PWM 85 on the flat the wheels settle near 1800 tick/s.
SPEED_WINDOW = .25  # s of encoder history per wheel-speed estimate (status every ~52 ms)
CLIMB_KP = .02      # PWM per tick/s below the target
CLIMB_KI = .06      # PWM per tick/s·s; holds the extra PWM a ramp needs
CLIMB_DELAY = 1.    # s after start before boosting: accelerating from rest is not a ramp
CLIMB_RELEASE = 3.  # extra PWM bleeds off this much faster once over the target (past the crest)

# Crossing straight-hold on the wheel encoders. A zero servo command is not a straight
# line: in the 2026-10-30 startup trace motor A ran 5% faster than B at pwm 84, and
# in both figure-8 crossings the car drifted left while vision held the steering at 0.
STRAIGHT_GAIN = .3      # turn units per tick the left wheel is ahead of the right
STRAIGHT_INTEGRAL = .3  # turn units per tick-second; supplies the steady trim an imbalance needs
STRAIGHT_LIMIT = 25     # bounded so a wrong wheel mapping gives a gentle curve, not a spin
# Holding the heading the car had when the hold started is wrong when the car was turning then:
# 2026-11-03 (corner 1.25, twice) vision steered +72…+85 right into crossing 2 and the hold kept the
# car 10-15° right of the crossing (mapped heading within ±6° from 170k to 184k), so it left the lane
# at 180-182k. With the lap map and the gyro the hold steers to the mapped heading instead: the
# offset between the gyro and the map is the median over HEADING_REF ticks before the hold (one
# successful lap stayed within ±7° of that target, the two failures were 10-14° off).
HEADING_REF = (1500, 8000)
HEADING_GAIN = 3.        # turn units per degree off the mapped heading
# CROSS_HOLD_BAND (2026-11-23, 093436Z and 104149Z lap 2 hit tunnel 2's wall/pillar): over 41 crossing-2 holds the target
# (mapped heading + offset) started −3.7…+5.1° (one +7.4) off the car's heading, but +10.0…+13.7° in four laps (two hit
# the tunnel, one was stopped, one got through), and those laps turned +7.5…+13.8° right of the straight before the
# crossing by 174-177k, the others −5.3…+6.8°: the car drifted right, the hold ran to 182k and T05 could not be made.
# The hold's target is kept within CROSS_HOLD_BAND of the median gyro heading over CROSS_HOLD_REF before the crossing (both
# crossings; at crossing 1 the normal holds stayed within −5.1…+8.2°, the two that went to +22° were the lost laps).
# The target itself started within the band in those laps (the car pointed −4…−10° left of the straight then); it
# was the mapped heading later on (174-177k) that took it right. HEADING_REF's 1.5-8k reaches back into T04's exit,
# so the band's reference is the straight's own 1.5-5k before the hold (164-168k at crossing 2).
# Over 41 crossing-2 holds measured against that reference: the three lost laps reached +9.6 / +15.0 / +16.6°, the 38
# others −10.2…+7.3° (two just over +7, the low ones the car's own heading at the start of the hold, pointing left).
CROSS_HOLD_BAND = (-10., 7.)
CROSS_HOLD_REF = (1500, 5000)
HEADING_LIMIT = 45

# Shortcut after the ramp: at the top, the ramp lane's left line ends where the shortcut
# opens to the left, and vision sees only the right line. Following lines there runs
# straight into the long curve. The climb boost marks the ramp; the shortcut then turns
# left at a fixed steering for a fixed encoder distance and hands back to vision.
# 2026-10-30 run: ramp top to junction ≈ 11 s (~20000 ticks) of straight two-line lane
# with no right-only frames; the junction gives a steady run of right-only frames.
RAMP_BOOST = 25          # extra PWM (integral) that means the car is on the ramp
CREST_BOOST = 5          # the boost has bled off below this: past the crest (mid-ramp it holds)
# 2026-11-02 (3000 / 1.15 run): at 194k the car ran into a person's foot, pitched up 30° and
# stalled; the stall boost read as a climb, the boost bled off as a "crest", and the 40k window
# after that fake crest ran out right at the real junction, so the shortcut never turned and the
# car drove off the platform. With a confirmed lap position a climb only counts within
# CLIMB_ZONE of the mapped climb, and a real climb while waiting at the "top" starts over.
CLIMB_ZONE = 15000
# The IMU's flat calibration drifts: on 2026-11-03 the flat floor read 3-5° (median 3.7°, the day
# before 1.6°), above CLIMB_TILT, so the climb phase started on the flat, the map speed stayed
# off and figure-8 crossings were driven as "slope" line following into the wrong lane. A run
# starts standing on the flat start line, so the pitch read there (up to PITCH_ZERO_MAX) is
# taken as level for that run.
PITCH_ZERO_MAX = 8.
# The pitch still goes wrong on the flat (2026-11-03: 1.9 s after the start −1.5° → +14.7° → −17°,
# seconds to recover; braking for a "downhill" stopped the car and pulsed it). With a confirmed lap
# position the pitch only counts in the mapped slope zones (ticks around the climb / downhill
# landmarks); elsewhere the car is on the flat floor and the control sees 0°.
UP_ZONE = (-10000, 20000)     # foot of the ramp, climb, crest, platform up to the junction
DOWN_ZONE = (-6000, 16000)
# Figure-8 crossings only where the map has them: 2026-11-03 at 3000 tick/s the curve after
# crossing 2 (181.7k, 10.7k past it) started a new crossing hold, which drove straight off the
# curve at 3100 tick/s. Mapped holds start 0.8k before to 7.2k after each crossing landmark;
# with a confirmed lap position, a hold outside CROSSING_ZONE follows the lines instead.
CROSSING_ZONE = (-4000, 9000)
# A hold that started inside the zone continues up to CROSSING_KEEP after the landmark: at 3000 tick/s
# the crossing-1 hold reached +9.2k still in the crossing, the switch to the single-line estimate
# steered +108 and the car swung ±20° along the straight after it (2026-11-03).
CROSSING_KEEP = 14000
# CROSSING_CORNER (2026-11-05, 131801Z touched the wall in T05 at the tunnel; the user: change the crossing hold): after
# crossing 2 lane_cv found no clean pair (both lines seen only 0.37 s after the island), so the kept hold ran to
# +14.2k = 185.2k, holding +10…+19 to the right while T05 turns left; the vision had the bend from 184.7k (−18 → −51)
# and its single-line estimate then jumped −51 → −4 → +2 → −100, the turn −63 → −24 → +10 → −122, too late (110817Z the
# same hold to +14.1k, but −51 → −65 → −100 and through). A kept hold now also ends CROSSING_CORNER_AHEAD before the map
# reaches CROSSING_CORNER: after crossing 2 that is T05 at 185.2k, so the hold ends at 182.2k (the replay there: both
# lines, +19…+30); after crossing 1 the map stays under 0.9 °/1000 ticks for +14k and nothing changes.
CROSSING_CORNER = .003        # degrees of heading per tick: a mapped corner
CROSSING_CORNER_AHEAD = 3000  # ticks
# The heading hold and the vision steering add the steering trim (vehicle._steer_trim, servo units;
# the learning below reads the sent command, which then includes it): on straights the car needs turn ≈ +10.5 for zero yaw
# (two runs, 445-667 samples: yaw = 0.27 × (turn − 10.5)), so a pure 3/° hold settled 3.5° left
# (seen −3…−6°). The trim is learned on mapped straights while both lines are followed.
# It settles at +12…+14 (50/127° per unit to the right). With firmware 2.4.0 the host still sends 2.3.0's angles
# (vehicle.RIGHT_LIMIT_DEG), so the trim is the same there.
TRIM_INIT = 10.
# Yaw damping from the gyro: 2026-11-03 at 2900-3200 tick/s the straight after the big right corner
# swung +127 ↔ −114 with ±60-75°/s yaw and a ~1.5 s period, growing, while the vision correction
# lagged the yaw by a few frames. The gyro has no such delay: the vision steering is reduced by
# YAW_DAMP per °/s that the car turns beyond what the mapped road asks for at this position and
# speed (map heading change × wheel speed), so a straight gets damped and a corner is left alone.
YAW_DAMP = .7
YAW_DAMP_LIMIT = 50
# CORNER_RECOVER (2026-11-05, the user: the car rides onto the left line in T01, T03 and T11, all right corners): with
# the vision correction at 95-100 (the car out by the outer line) the straight-line limits still held the steering
# back, steer_ref leaving 0.49-0.64 of the P term at 3150-4110 tick/s and the yaw damping taking 16-28 units because
# the car turned faster than the mapping lap there; T01 sent a median 110 and never reached full lock, T11's exit at
# 4109 tick/s 101 (101638Z; the best lap 073408Z the same: 105, 119, 116). In a mapped corner (|map yaw| ≥ CORNER_YAW)
# both limits fade out as the correction towards its inside goes from CORNER_RECOVER[0] to [1] %; straights unchanged.
# Off again after one run (10:34 UTC, (70, 95); the user: strange): T01 and T02 went to full lock as meant, but out
# of T02 the car swung from +127 to −81 with the yaw +74 → −59 °/s and the correction to −92 (the best lap: −28…+107,
# +60…−27 °/s, −39), and T03 was lost after crossing 1. None = off (the limits as before); a pair turns it back on.
CORNER_RECOVER = None
# HEADING_SYNC (lap-map.json "heading_syncs", 2026-11-18 07:4x): T03 is 25k past the last landmark (crossing 1), and
# where the car really turned in (heading 10° right of its mean on the T02-T03 straight) its lap position read
# 142.7-145.2k in seven runs (060558Z 145.2k and 064900Z 145.1k took T03 smoothly; 055120Z 143.4k, 073759Z 143.1k,
# 061145Z 142.7k came in fast, wide, correction 100). Each item averages the gyro heading over "ref", and in "window"
# the first sample "deg" past that mean (right turn unless "right": false) sets the position to "at" (if within
# HEADING_SYNC_TOLERANCE of it); before that, from ref's start to "at", the target also looks "slack" ticks on.
HEADING_SYNC_SAMPLES = 20
HEADING_SYNC_TOLERANCE = 6000
# A sync's own "tolerance" (lap-map.json) replaces HEADING_SYNC_TOLERANCE (2026-11-20, 103125Z: the crossing-1 hold
# ran to 138.6k, vision brought the car back right at +78…+82 and the T03 sync fired at the window's first sample, at
# 139.0k (5974 short of "at"); the jump put the speed targets and the feed 6k ahead, the car accelerated through T04
# as if past it and ran off at its exit. The 19 other T03 syncs in 8 runs that day came at 144.9-147.2k).
# Per corner (lap-map.json corner "recover": [lo, hi], 2026-11-18 07:3x; the user: fix T03): the approach braking had
# the car within ~100-300 of the target at T03's start in the last four runs (4059-4180 at 144k against 3817), but
# from 144k to 147k the correction sat at 100 (the car out by the outer line) while the steering gave only 83-100:
# steer_ref left 0.53-0.55 of the P term at 3600-3800 tick/s. 071148Z then went to full lock at 146k and dropped
# 3234 → 1594 in 0.3 s (T03 +0.4 s). Only T03 gets the band (70, 95) for now: T02's exit, where the global trial swung,
# keeps the limits.
CORNER_YAW = 15.           # °/s the lap map's road turns at this position and speed (LapTracker.yaw_rate)
# CORNER_YAW_BAND (2026-11-05 11:37 UTC, 64.257 s; the user: into T05 it cuts the edge, T05-T09 steer not smoothly):
# the map's yaw is the heading change over ±GEO_BINS bins, so short sharp corners read low (T05 −18 °/s mapped, −44
# driven; T06 +28/+34; T08 +23/+30), and the yaw damping worked against the vision's correction in 73-100 % of the
# T05-T08 frames by a median 12-20 turn units (T05 went wide, the right line under the car beside the pillars). In a
# mapped corner (|map yaw| ≥ CORNER_YAW) only the yaw beyond this band is damped: the medians T05 18 → 12, T06 14 → 7,
# T07 12 → 1, T08 15 → 6, T09 8 → 1 units on that lap; straights and gentle curves (622 of its 1127 frames) unchanged.
# Off again after one run (the user: worse, every corner strange, pushing then turning too much): 0 = the full damping.
CORNER_YAW_BAND = 0.
# CURVE_FF (2026-11-05, the user chose it after 123613Z: T05-T09 kept steering, out wide and pulled back): a corner's
# steering came only from the vision correction, so the car ran towards the outer line until the correction was big
# enough. In the last 8 runs it averaged +40…+51 % through T06-T09 (+39…+66 in T01-T04), 69-78 % of those frames on one
# line and 12-30 % at the 100 cap; the replay of 123612Z had the lean term at its 30 cap and the offset at +70 outside,
# then −58 inside, the yaw −36…+77 °/s where the map asks +17…+37. Now the vision steering gets CURVE_FF_SHARE of what
# the mapped curvature CURVE_FF_LEAD s ahead needs (CURVE_FF_PER_UNIT: median over the corner groups of 8 runs; 123613Z
# read 0.22-0.24 per 1000 ticks, its steering turning 20-35 % more per unit), at most ±CURVE_FF_LIMIT: T06-T09 ~30
# units, T01-T04 36-38, about half of what the best lap sent there. The vision corrects the rest; the trim learning
# leaves it out. Not from the climb landmark to the end of MAP_DESCENT (ramp, platform, shortcut and its lane,
# descent): the map's smoothing has the shortcut turn's −36 before its trigger and +10…+43 on the ramps.
# First run with it (130243Z, 13:02 UTC; the user: off the track after T2): T02 itself went well (correction about +10),
# but the steering turned 0.227 per 1000 ticks per unit (123613Z 0.224, the 8 runs before 0.164-0.171), so the feed
# was ~80 % of the need, and the map's T02 runs on ~1-1.5k past where the lane straightens: at its exit the correction
# went +3 → −33 while the feed stayed +40…+45, the turn +15…+59 (without the feed −5…−25), the car cut inside, lost
# both lines for 2.4k and the held turns (+87, then −59 for 0.7 s) took it off. CURVE_FF_PER_UNIT 0.17 → 0.225 per 1000
# ticks (T02 45 → 34, T06-T09 30 → 23), and the feed yields to the vision: with the correction against it (the car
# already on the corner's inside) it fades out, none left at CURVE_FF_YIELD %.
# CURVE_FF_BOOST (2026-11-20, 071130Z 54.46-54.87 s; the user: the bends before the climb still not good, wants the
# wheel set once at the grip limit, not corrected all the way): in T06-T08 the feed gave 1-35 units while the vision
# correction climbed to its 100 cap mid-corner (T06 78 → 100 over 193-197k, T08 straight to 211k, then full lock
# 213.5-214.3k) and swung back (T06 −25 at 199k). A corner "ff" above 1 raises its share towards the whole mapped
# need (1.6 × 0.6 = 0.96); the boost stays inside that corner, so the feed reading the next corner (T08's last
# ~350 ticks read T09) keeps the plain share.
# CURVE_FF_FULL (2026-11-20, the user after 103158Z: the bends before the climb still not smooth, the wheel keeps
# moving): over 8 laps T06/T07/T08 turned 57.7/67.6/101.1° in 6.6/7.3/9.3k (8.8/9.3/10.9° per 1000 ticks) and the car
# turned 164-171e-6 °/tick per unit at 3000-4000 tick/s, not CURVE_FF_PER_UNIT: a steady 53/56/66 units. The feed gave
# 20/26/36 on average (capped at CURVE_FF_LIMIT), so the vision made up the rest only once the car was off line: the
# turn swung with a standard deviation of 52/38/33 around a mean of 39/46/67. A corner's "ff_limit" replaces
# CURVE_FF_LIMIT where its own boost applies (not where the feed reads the next corner, so T08 → T09 keeps 45), and
# "ff": 2.2 (× 0.6 = 1.32 ≈ 225/165 × 0.97) lets the feed carry the corner; the yield to the vision stays.
# CURVE_FF_SOFT (104149Z, the user: the combination now ran wide and corrected all the time): at T06's exit the
# correction went +18 → −5 → −36 in 0.1 s and the yield took the feed 49.5 → 34.5 → 0 (turn +20 → −76, yaw +46 →
# −41); T07's exit 66.5 → 29 → 10 and T08's end 78 → 35 the same way. The old feed (1.6, cap 45) had the same cliff,
# smaller. Now "ff" 2.0 / "ff_limit" 60, and "ff_yield" 50: the feed is gone only at 50 % towards the inside.
# CURVE_ARC (2026-11-20, the user's photo of T06-T08 after 104149Z: the ideal is one smooth right-hand arc, the car
# instead runs out, cuts in and runs out again). The mapped curvature itself carries that weave (it was learnt from
# such laps: dips at 199-200k and 206-207k between the corners) and reads ~0.72 of the gyro (map 153.7° from 191.6k to
# 215.05k; 9 laps turned 204.1-216.6°, mean 212.5° in 23.4k: 9.07° per 1000 ticks, 165e-6 °/tick per unit → 55).
# A lap-map "arcs" zone replaces the feed by its constant "turn" and the yaw damping's expected rate by its
# "curvature" × speed, faded in and out over "ramp" ticks to the usual values, yield to the vision at its "yield" %;
# it ends where T08's feed starts reading T09 (215.05k), so from there on everything is as before.
# CURVE_ARC_PROFILE (110403Z 53.06-53.16 s; the user: the arc's second half is right, the first still bad, and into the
# ramp it steers right hard): one 55 for all three under-fed T08 (10.9° per 1000 ticks against T06 8.8 / T07 9.3): the
# car was out by +20…+48 through 209-215k, turned only 38-43° of the usual 212k→lip 86-94° before 215k, and at 216k the
# left line crossed ahead (+65…+100, full right lock to the lip; earlier runs +15…+26 there). A "profile" of
# [pos, turn] points (53 / 56 / 66 from each corner's gyro curvature ÷ "per_unit") replaces the one turn.
# 111614Z (52.15-52.82 s): T08 into the ramp now steady (+6…+34, turn 68-113 to the lip, was +49…+100 at full lock),
# but out of tunnel 2 the car rode the left line for 4k (188-192k, +40…+60) with the turn at 12-36: the road already
# bends right there (gyro +2.6…+6.2° per 1000 ticks from 188.5k) while the map still read a left bend (−6…−13°/s), so
# the yaw damping held the car out and T06 was entered wide (vision +70, yaw 74-86°/s, then −74 at its exit). The arc
# now starts at 187.5k (T05's left bend is over by 187k) and rises 15 → 30 → 40 → 53 to T06.
# Reverted the same day (112313Z hit the ramp's side): with the early start the car ran on the inside from T06 on, had
# turned 214° from 187.5k by 211k (other laps 170-184°) and went into the ramp's side at ~2900 tick/s; the arc is back
# at 191.6k as in 111614Z.
# 112946Z (52.12-52.75 s, up the ramp every lap; the user: the start of the bend still cuts the inner line, half
# outside): out of tunnel 2 the car again rode the left line (+45…+66 at 188.5-192k, turn 16-40, the yaw damping taking
# ~25 against the map's left bend), entered T06 wide, the turn went to 80-110 and the yaw to 69-86°/s, and at T06's apex
# it crossed the inner line (197-198k, −56…−89). In 112313Z the early start had made T06 itself smooth (−6…−29); what
# turned that lap in at T07/T08 was SIDE_RECHECK relabelling the inner line, now confined to SIDE_RECHECK_ZONE. So the
# arc starts at 187.5k again, gentler: 10 → 20 → 35 → 50 → 53 (the damping's expected yaw follows it).
# 115320Z (50.06 s with ZONE_FULL; the user: the combination still cuts the inside): inside before T06 (−19…−33 at
# 191.5-194k) → 5 → 10 → 18 → 40 → 53; and the feed swung with the vision through the arc's yield (T06→T07 the car a
# little inside, −20…−26, the feed fell to 26-35, the car went out to +37, the feed came back to 56 with the vision on
# top, yaw 58-67°/s, and T07's exit crossed in to −77): the arc's "yield" 50 → 150, the feed now carries the road's
# bend and the vision alone moves the car across (at −50 the feed keeps 2/3).
# 115925Z (49.57 s; the user: the bend before the climb good now, the combination can go faster and still cuts the
# line): the car sat inside (−16…−41) at 197.5-200.5k and 204-208k with the wheel at 5-30 and the yaw at 7-31°/s, i.e.
# the road itself nearly straight there; a constant arc pushed it in. The profile now follows the road: the median
# gyro curvature over 7 runs in frames with |correction| < 15 per 1000 ticks (T06 10.4-11.4, 198-200k 2-4, T07 up to
# 13.6, 207-208k 4-6, T08 up to 12.8°/k) ÷ per_unit, 600 ticks early for the steering's lag.
# CURVE_ARC_VISION (120852Z, 50.06 s, T07 1.76 s): the combination now swung across the lane every ~6k by ±60-75 %
# (inside at 191-194k, T06's exit −34…−59, out at T07 +38…+75 with the yaw at 76-97°/s against the road's ~56, back in
# at T07's exit −46…−77): with the feed on the road's bend the vision's full P/D on top overshot at 4100-4300 tick/s.
# The arc's "vision" scales the vision steering inside the arc (faded with its weight); 0.6.
# ARC_PURSUIT (2026-11-23, the user after 091139Z and another team's video: their car stays on the lane's centre
# through T06-T08 in ~7.5 s from tunnel 2 to the ramp, ours took 7.21 s but rode the lines): the arc's open-loop feed
# turned the car while steer_ref left the vision ~0.54 of its P/D at ~3700 tick/s, so the car settled off the centre
# and was brought back slowly. Inside the arc the vision now follows the centre line at "vision" 1.6 (~0.86 of the
# P/D at 3700 instead of 0.54) and the feed only helps at "feed" 0.6 of the profile; the yaw damping still expects
# the full profile's yaw (the road's bend).
# 092106Z (50.27 s): the inside cuts shrank (min −32 → −23, T07's exit −17…−29 → −2…+11) but mid-T06 sat out at
# +28…+43 (195-197k) to make up the feed: "feed" 0.6 → 0.8.
# ARC_DAMPING (094901Z, three laps 50.17-50.37 s; the user: the combination good on one lap, on the lines on another —
# why so uneven?): with the P at 1.6 the lane position swung every ~6k by ±25 (lap 2, |correction| ≥ 60 0 %) to ±45-50
# (lap 1 19 %, lap 3), depending on how the car left tunnel 2. The arc's "damping" 1.8 weights the vision's derivative
# term only (vehicle.py _damping_scale), so the swing is damped without softening the pull to the centre.
# Back to 1.0 after one run (100147Z): the combination snaked from lock to lock (+127 ↔ −124, correction ±60…±100)
# and left the track; the hook stays at 1.0.
# 101226Z (49.97 / 50.37 s, lap 3 stopped on the ramp): laps 1-2 clean (|correction| ≥ 60 3.0 / 7.1 %), lap 3 at the
# same speeds (199k: 3398 against 3422 / 3485) grew a swing from T06's exit (−44 → +100 → −100 → +100, lock to lock)
# and reached the ramp's lip nearly stopped and off line: at "vision" 1.6 the loop has too little margin. 1.6 → 1.3.
# T05 ARC (093436Z ran wide into the tunnel-2 pillar: the crossing-2 hold lasted to 182.1k, then only the left line was
# seen and the single-line correction read −47…−51, the turn −33…−39, the yaw −20…−29°/s, where the 24 laps that got
# through turned −35…−48°/s). T05's mapped feed was −2…−13 and the yaw damping expected the map's ~−16°/s, so it pushed
# back against the real −40. An arc "T05" (180.5-187.4k) carries the median gyro curvature of those 24 laps per 500
# ticks (600 early) at "feed" 0.7, and the damping expects that bend; TUNNEL2_LEFT and the island guide are unchanged.
# Removed after one run (093809Z): with the feed (≤ −41), the vision (−60…−80) and TUNNEL2_LEFT (−25) together the car
# turned −46…−56°/s at 182-186k, was at the tunnel's left wall by 187k (+75…+100); lap 2 hit it at 188.6k.
# Back to 1.0 after one run (121617Z; the user: T06 and T07 run over the white line, nearly four wheels out): at
# T06's exit the car crossed the inner line (−61…−90 at 198-200k, was −34…−59) and 0.6 × steer_ref left the turn at
# −12…−17 there; T06's scale 1.15 (≈4200 in, yaw 50-62°/s against the road's ~45) is back at 1.0 too.
# 122644Z (the user: the combination still runs off): |correction| ≥ 60 over 193-215k was 0 % in 112946Z L1 and
# 115925Z (constant 53 / 56 / 66 arc), 17-26 % from the road-curvature profile on (120852Z, 121617Z) and 35-39 % in
# 122644Z with T06 back at 1.0 and the vision at 1.0: the measured-road profile itself was worse. The arc and the
# T06 / T08 scales are back at 115925Z's (profile 5 → 10 → 18 → 40 → 53 / 56 / 66, T06 1.0, T08 1.0).
# 123845Z lap 1 (49.84 s, |correction| ≥ 60 0 %, T07 −11…+36 and T08 −11…+29 with the wheel ≤ 107): T07 1.35 → 1.45 and
# T08 1.0 → 1.1; T06 (its exit still −48) stays at 1.0. T10 (the shortcut) 1.0 → 1.1 (the user: faster there too),
# back to 1.0 after 125052Z went off the platform at the shortcut (JUNCTION_SPEED).
CURVE_FF_SHARE = .6
CURVE_FF_PER_UNIT = .000225  # degrees of heading per tick per turn unit
CURVE_FF_LEAD = .15          # s
CURVE_FF_LIMIT = 45.
CURVE_FF_YIELD = 20.         # % vision correction against the feed at which it is gone
# LEAN_SPEED (2026-11-06, 091702Z; the user: T04 ran right over the right line, T09 cut onto the ramp on the right): the
# vision correction is the offset plus a lean term (detector heading_gain × the lines' lean, at most lane_cv
# HEADING_LIMIT 30 %), and the whole correction is scaled by steer_ref / speed. In T04 the lines leant 37-69°, the term
# sat at +30 while the car moved from +19 to −18 (inside) and the correction stayed +12…+29; at 2300 tick/s the term alone
# was ~42 turn units on top of the feed's 37 (the corner needs ~62), so the car settled ~12 % inside, −27…−43 at the exit.
# T09's foot the same (+30 with the car 20 % right). At speed it is the other way: at 4800 the same +30 is only ~20 units
# and T03 turned in late. The lean term the steering sees is now LEAN_SHARE of it times speed / steer_ref (at least 1),
# so its turn is LEAN_SHARE × gain × term at any speed: T04 42 → 24, the foot 48 → 24, 4000 unchanged, T03's entry 20 → 24.
# Only while following lines, not for a correction at its ±100 cap (the offset there is unknown). Logged as lt.
# MAP_OFFSET (2026-11-06, 093427Z 65.998 s; the user: adjust T04): from 156k to 161.5k the car sat inside at a correction
# of −31…−40 for 2 s; the vision asked left, but the map's T04 runs 2000-3000 ticks late (four runs' driven yaw), it still
# asked +23…+43 °/s there with the car near 0, so the yaw damping added +18…+38 to the right. A lap-map corner's "offset"
# is added to the position the yaw damping and the feed read the map at, from that far before its start: T04 2000
# (open loop on that exit: turn +2…−21 → −5…−34).
LEAN_SHARE = None            # off again after one run (092649Z: T04's exit −77, the car reached the lip on the left)
LEAN_LIMIT = 30.             # lane_cv HEADING_LIMIT
# A lap-map corner's "ff" (0…1) scales the feed there (2026-11-06, 090656Z 66.4/66.7 s at map_corner 1.48; the user:
# T09 turns up the ramp far too early, on the ramp's right line, easy to roll): before the lip the lines bend hard
# (lean 40-53°), the lean term sat at its +30 cap while the car was already ~20 % right of the lane centre (offset
# −16…−22), so the vision still asked +8…+19, and the feed added +26…+36: the car came onto the ramp on its right side.
# T09 "ff": 0 leaves the anticipating to the lean term (open loop: turn before the lip +56…+88 → +21…+62).
TRIM_RATE = .01          # per command step (~5 s time constant at 20 Hz)
TRIM_CURVATURE = .0015   # deg/tick: mapped straight
SHORTCUT_MIN = 8000      # ticks past the crest before a trigger counts (single-line ramp top)
SHORTCUT_WINDOW = 40000  # ticks past the crest after which the shortcut is given up
SHORTCUT_FRAMES = 3      # consecutive right-only frames that mean the left line has ended
# Primary trigger: the dashed line lying across the junction (lane_cv dash_row, the row where
# it crosses the car's column) reaching shortcut_row. Its row speed predicts where it will
# be once this frame's age and the servo's travel have passed, so a faster car turns earlier
# in the image and at the same place on the floor. Left-line end is only a fallback when no
# dashes were seen. 2026-10-30 run7 replay: dashes visible from row .19, growing ~.23/s.
TURN_LAG = .1            # s from the command to the wheels actually turning
DASH_SEEN_ROW = .15      # rows above this are too far to be the junction dashes
DASH_MEMORY = .5         # s a dash sighting blocks the left-line fallback
DASH_FRAMES = 3          # consecutive sightings of one approaching line before it can trigger
DASH_JITTER = .03        # a row may step back this much between frames and still be the same line
DASH_LEAD = .12          # most the prediction may add to the seen row (a bad rate must not fire early)
# "dash" mode drops the ramp requirement (runs started on the platform, 2026-10-30 run8).
# Crossing dashes appear nowhere else on a normal lap (two full figure-8 laps replayed:
# none in the car's path), so only the dash trigger is used, never the left-line fallback,
# which a left curve would set off. After a turn it re-arms once past the shortcut's dashes.
DASH_REARM = 6000        # ticks after a dash-mode turn before dashes can trigger again
# That assumption failed on 2026-11-02 (video 97.3 s; second run 14.4 s): at the foot of the
# ramp the wooden plank and a tape fragment passed as crossing dashes, and the full-left turn
# took the car off the track in the right-hand curve before the climb. The junction is on the
# platform after the climb, so with the IMU a dash trigger needs the nose level (below
# CLIMB_TILT), and either a climb within SHORTCUT_WINDOW ticks or, before any climb, the first
# DASH_START ticks of the run (runs started on the platform). A shortcut turn clears the climb.
DASH_START = 25000       # ticks from the start of a run in which a trigger needs no climb
# With a confirmed lap position the junction is known: the three good shortcut turns started at
# +1.00, +1.01 and +1.06k from the mapped junction (lap position 0), so the map is that consistent
# there; the one that hit the end of the median on 2026-11-03 started at −2.76k on a dash seen early.
# Dash and left-end cues only count inside JUNCTION_WINDOW, and at JUNCTION_FALLBACK the map itself
# starts the turn.
# 2026-11-03 13:19 (corner 1.45) no dash cue came and the map turned at +1.09k; the dash turns of the four
# runs before started at +0.67…0.90k (mean 0.76k). The late turn came out at the right edge of the shortcut
# lane (the others about half a lane right of its centre line), and the car went over that edge.
# The check sees the lap position of the previous step: at 1800-2100 tick/s the turn starts 90-190 ticks
# past the threshold (2026-11-04 02:47: 750 → started at +0.91k, came out at the right edge again, the
# centre line beyond view, and the car went over the edge and off the downhill). 600 starts it at about
# +0.70-0.79k, where the turns that came out best started.
# 2026-11-18 06:5x (the user: T10 still turns late and never uses the room on the left — the inner corner is now a
# 45° chamfer): with JUNCTION_SPEED 2600 every turn of the last four runs started at +515…+670, the step after the
# window opened, whatever shortcut_row was (.35, .30, .25) — the window, not the dash, set the trigger. It now opens
# at −1200 (the early dash of 2026-11-03 that hit the median's end fired at −2.76k) and the map's own fallback is at 0.
# SHORTCUT_LEFT_GONE (2026-11-23, the user after 102136Z: the dashes were not even in view, why turn left?): at the
# junction the platform's left line ends. Over 79 shortcut turns the last 8 frames before the trigger showed the
# right line only (or no line) at least 2 times in 77 (58 of them all 8); the two that saw both lines in all 8 were
# the two falls (125052Z lap 3, 102136Z), the map's fallback firing 4.5-7k early after a slipping climb. A cue
# (dash, left end or the map) now starts the turn only with at least [0] of the last [1] frames without the left line.
SHORTCUT_LEFT_GONE = (2, 8)
JUNCTION_WINDOW = (-1200, 4000)  # (500, 4000) until 2026-11-18
JUNCTION_FALLBACK = 0            # 600 until 2026-11-18
# Most wheel speed the lap map asks for around the junction (lap_map JUNCTION_ZONE): at 3300 / 1.45 the turn
# started at ~2075 tick/s and came out where the centre line was in view; at corner 1.55 the map would ask 2365.
# 2100 → 2600 (2026-11-18 06:3x; the user: the inside corner of the shortcut (T10) is no longer a right angle, the
# platform now runs on behind the white L, the car may cut it; goal a steady 58.5 s). Last five turns: triggered at
# 2074-2283, 1.15-1.49 s at full lock and PWM 95 (the speed sank to ~2100), the map held 2100 to +3k after it. Now the
# approach is capped at this, the turn holds it (SHORTCUT_HOLD: the flat feed-forward of this speed plus the full-lock
# scrub, ~134 PWM instead of 95), the cap ends 1k after the junction (lap_map JUNCTION_ZONE), and the trigger comes
# earlier (shortcut_row .35 → .30 on the car) so the faster, wider turn uses the cut corner.
# 2600 → 2900 (2026-11-20, the user: the shortcut can go faster; 123129Z entered the full-lock turn at ~2570-2820
# and left it at ~3530 with PWM 134) and back to 2600 after one run: with T10's scale at 1.1 too, 125052Z lap 3 came
# into the turn at 2825, the turn ended after 1753 ticks and 27.4° (others 33-42° over 2134-2616), the shortcut lane's
# gyro hold then steered −100 at ~3700 (yaw −124…−140°/s), lost the lines, spun and went off the platform.
JUNCTION_SPEED = 2600
# Both false triggers came in a hard right-hand curve (mean turn +90…+100 over the last second;
# the pitch only reached 3.7–3.9° at the trigger itself), and the junction is approached
# straight or already turning towards the shortcut: steering the other way blocks a trigger.
AGAINST_TICKS = 1000     # recent distance whose mean steering is checked
AGAINST_TURN = 40        # mean turn units away from the shortcut direction that block a trigger
# After the turn the platform's island tip and dashes look like a figure-8 crossing to
# lane_cv, whose straight hold then kept the car's (over-turned) heading into the platform
# edge (2026-10-30 run9). There is no figure-8 crossing up here: follow the lines.
POST_TURN = 6000         # ticks after the shortcut turn that ignore the crossing hold
# The shortcut lane has a dashed centre line that leads straight onto the descent ramp (the user's
# suggestion, 2026-11-03), while the lane's left edge narrows in towards the ramp. Line following
# took the dashes for the right edge of a half-width lane: in the 100.3 s run the car came out of
# the turn on them (video 70.1 s), the single-line estimate (remembered width 91 %) put the target
# half a lane left, turn −114, the heading went on to −107° and the car followed the left edge in,
# steering up to +127 just before the crest. From the end of the turn until the descent the car
# now centres on the dashed line itself (lane_cv dash_correction), with the gyro damping against
# zero yaw (the map's yaw there is that run's wobble). A frame without the line reuses its last
# correction for DASH_GAP seconds; after that the line following above applies again.
DASH_FOLLOW = 16000      # most ticks after the turn (the descent landmark comes ~14.5k after its end)
# Tried 2026-11-04 and reverted: holding the gyro heading on over the descent's crest (to 1.5k past the landmark,
# since vision there steered ±91…127 in 6 of 13 runs). In the next run the car came out of T10 wide, never got
# back to the centre dash, held its heading across the right line where the lane narrows to the ramp and fell off
# the descent (the user's photo and description). The hold now ends at the crest again, as before.
# The shortcut lane's own hold was too soft to get the car onto the dash: released 23° short of the lane's heading
# at −56°/s, it took ~2.5k ticks to line up (drifting right, the dash from +30 to −195 %), then turned towards the
# dash at only 4-7°/s, so when the dashes end (~10.5k; never seen after 11k in ten runs) it was still −24…−110 %
# off in most runs. It now steers with the ramp hold's DASH_GAIN / DASH_DAMP (6 / 0.6 instead of 3 / 0.7, about
# twice as fast), the gain falling as DASH_GAIN_SPEED / speed above that speed.
DASH_GAIN = 6.
DASH_DAMP = .6
DASH_GAIN_SPEED = 2500
# DASH_KI (2026-11-05, the user agreed; 121633Z stopped by hand before the descent): the hold is trim + P + D, and the
# trim is learned on the floor's straights (9.3 that run) while on the platform's lane the car goes straight at about
# +2…+7. In the last ten runs the heading settled 0.9-3.2° right of the hold's target on 10.5-16k (that run +2.4°:
# ~250 ticks to the right by the descent, the way the car went off it on 2026-11-04). An integral takes up that offset:
# DASH_KI turn units per degree·second, only while within DASH_I_BAND of the target (not on the swing out of the turn),
# at most ±DASH_I_LIMIT; it starts from 0 at every shortcut turn.
DASH_KI = 3.
DASH_I_BAND = 6.
DASH_I_LIMIT = 20.
DASH_GAP = .3
# The second run with it (100.0 s) steered on dash_correction like a lane: the car came out of the
# turn right of the line and still turning (24° short, −45°/s), −76 % on top of that took it 15° past
# the lane, then it crossed the line every ~2 s (37 % of the stretch at full lock, 17 % before), and
# when fill_dashed lost the line (two stripes in view) line following pulled it 22° past the lane.
# The lane's direction is known: the turn's own target (approach heading + shortcut_angle; the car's
# mean heading on the lane was within 0.6° and 3.5° of it in the last two runs). With the gyro the
# car now steers to that heading (HEADING_GAIN, yaw-rate damping YAW_DAMP, up to DASH_STEER_LIMIT so
# the end of the turn can be caught), and the line only adds a bounded bias towards itself:
# DASH_LATERAL degrees per % of half the width it is off at the bottom row (lane_cv dash_near), at
# most DASH_LATERAL_MAX. Without the line the bias keeps its last value for DASH_GAP, then 0.
DASH_LATERAL = .3
DASH_LATERAL_MAX = 12.
DASH_STEER_LIMIT = 100
# Lines seen while the car still swings out of the turn are unreliable (two of three runs: a line far
# right for one frame at the release, the centre line was on the left): the bias fades out with the
# yaw rate, to none at DASH_BIAS_YAW °/s.
DASH_BIAS_YAW = 50.
# In all three runs with the gyro steering, the "centre line" seen in the first 0.6-1.2k ticks after the
# release was the junction's dashed lane edge on the right (dash_near +55…+152 %), the real centre line
# showing up on the left later; 2026-11-03 13:19 the bias towards that edge took the car over it. The
# line only counts once the car is DASH_SETTLE ticks past the end of the turn (1200 until 2026-11-04 02:47,
# when that edge was still seen 1.28k after the release and the bias took the car 11° right).
DASH_SETTLE = 1500
# The downhill from the map: 2026-11-03 13:19 the IMU pitch jumped to +48° at the crest (a stalled read),
# then read +6…+14° all the way down (rolling freely, the accelerometer sees almost no tilt), so the
# downhill was never detected: PWM 0 down the slope, 1876 → 4700 tick/s, and the car crashed at the bend
# at its foot. With a lap position the downhill braking also runs from MAP_DESCENT[0] before the mapped
# descent to MAP_DESCENT[1] after it (the tracker was within 0.1k there in the runs before: it is
# re-synced at the shortcut turn, 16k earlier).
MAP_DESCENT = (300, 9000)
# MAP_DESCENT_TILT: 2026-11-04 02:33 (3500 / 1.55) the pitch jumped to +34.9° at the crest again and read
# +1…+20° all the way down; the map started the braking, but its feed-forward scales with the pitch's tilt
# (0 here) and the downhill only "level" let it drive forward: 2094 → 2993 tick/s before the PI caught up
# (target 2300). Past the mapped descent, a pitch that does not read the slope counts as the slope's
# own −17° (SLOPE_SIN) for the brake.
# A faster downhill (the user, 2026-11-03): it ends in the sharp bend at its foot (full lock at 25.6-26.9k,
# 1180-1680 tick/s in the last runs), so with a lap position the slope's target falls to BEND_SPEED at
# BEND_AT after the mapped descent, braking ahead at BEND_DECEL (the slope brake took 1984 → 1432 tick/s
# in 0.2 s at the crest of the 13:34 run).
# 2026-11-04 (3200, 66.6 s; the user: it clearly slows before the foot and creeps into the bend, keep one speed from
# the downhill into the bend): the braking from 3995 ticks before the bend took 3200 → ~1400, and the bend's entry
# never exceeded 1870 in 20 runs. Now the slope and the bend's entry both run at descent_speed (no braking curve;
# lap_map keeps it as the bend's floor). 16.4k → 26.9k took 4.15-4.18 s; at one speed that is 4.36 s at 2400,
# 4.02 s at 2600, 3.74 s at 2800.
# 2026-11-05 (2900, 64.99 s; the user: the bend is at its limit, the slow-down before the crest still too
# conservative): the crest carries lap_map CREST_SPEED and the slope's target falls to descent_speed by
# lap_map SLOPE_SETTLE (7.5k), 1.5k before the bend, which still gets descent_speed.
BEND_AT = 9000
BEND_LENGTH = 2000       # ticks of the bend itself (the slope may last into it)
# From BEND_HANDOVER before the bend (0: at it, where the slope runs out) the lap map's speed control drives, whatever the pitch: the slope brake
# never drives forward while the pitch reads below −slope_deg, and with the pitch right (2026-11-04 03:01)
# the "down" state lasted into the bend (−12…−5°): PWM ≤ 0 against the full-lock drag, 2209 → 653 tick/s,
# the bend 1.98 s (1.58 s at 72-86 PWM when the map had it). The map keeps the bend's floor there
# (lap_map: descent_speed, at least KEEP_FLOOR_AFTER_DESCENT) and still brakes (MAP_BRAKE) when over it.
BEND_HANDOVER = 0   # at 500 (the slope's last −12°) the map's 62 PWM would take the car into the bend at ~1900
# RAMP_CROSSING: there is no figure-8 crossing on a slope either. 2026-11-02 (two runs after
# 17:38): at the foot of the ramp the wooden plank and kerb beside the lane gave lane_cv folds,
# its crossing hold locked the heading at pitch 4.1° / 5.4° in the right-hand curve, and the
# car climbed straight off the side of the ramp (pitch 27–55°). With |pitch| ≥ CLIMB_TILT the
# crossing hold and island guide are replaced by line following, as after the shortcut turn.
# The fixed turn assumes a straight approach. 2026-11-02 run (re-taped junction, video 120–127 s):
# vision steered left into the shortcut from 120.2 s (the left line's end cap and the junction's
# right line), dash tracks kept breaking while the car turned, and the trigger fired at 124.6 s
# on the shortcut's own centre line; the full fixed turn on top of ~60 % already turned took the
# car across the centre line towards the platform's left edge. The turn now covers only what is
# left: steering × distance over the last TURN_WINDOW ticks counts against the shortcut's own
# |shortcut_turn| × shortcut_ticks, and a turn already done by vision ends at once.
TURN_WINDOW = 4000       # ticks of recent steering that count towards the shortcut turn
# SHORTCUT_PRE (2026-11-05, the user: the T10 shortcut now comes out too wide, nearly off the platform, twice): in the
# runs before, the vision was already steering left (−55…−113) in the 0.25 s before the trigger and the car turned at
# −28…−46 °/s when it fired; in those two (110817Z, 112339Z) it steered right (+26, +32) just then, the servo first had
# to swing across, the turn took 1.50-1.57 s instead of 0.93-1.14 and the car was 11-14° short 1.5 s later (−83/−84°
# against −94…−98°). Waiting for the trigger ("top"), from SHORTCUT_PRE[0] ticks before the mapped shortcut to
# SHORTCUT_PRE[1] past it (112339Z's position was 600 ahead when the trigger fired) the vision may not steer right of
# straight (the trim).
SHORTCUT_PRE = (1500, 2000)
TURN_SKIP = .15          # a remaining turn below this fraction is not made at all
# With the gyro the turn is measured as heading instead (config shortcut_angle, 0 = ticks as
# above). 2026-11-02: the good shortcuts settled 85-94° from the approach heading (the mean over
# 1.5-4k ticks before the trigger) with the turn released at 63-70°; the run that left the
# platform came in steering right, the fixed 2800 ticks released at 55° and the line following
# then steered back to 42°. The turn now ends SHORTCUT_LEAD before shortcut_angle (the car keeps
# rotating while the servo comes back) and never runs past twice shortcut_ticks.
HEADING_BACK = (1500, 4000)  # ticks before the trigger whose mean heading is the approach heading
SHORTCUT_LEAD = 12.      # degrees the car still turns after the release (at least)
# …and more when it is turning fast: after releasing at 76-77° the car went on to 93°, 96° and 109°
# (2026-11-03, yaw −50°/s at the last release). The release comes LEAD_TIME × |yaw rate| early.
LEAD_TIME = .5
# The platform's dashes break up into V shapes for lane_cv's island guide (−45 % at 124.1–125.4 s
# in that run). Within DASH_NEAR of a dash sighting, the island guide falls back to the hold.
DASH_NEAR = 2.
# ISLAND_RIGHT (2026-11-20; the user: the car still hits the wall before tunnel 2): over 35 laps (11/18-11/20) the V
# after crossing 2 was passed on its right or straight on in every lap that got through; the guide chose "left" (−45
# for ~4k ticks, heading −9°) only in 065850Z and 070330Z lap 2, and the crossing hold then steered +20…+25 back, so
# the car came into T05 aimed at the tunnel-2 pillar and hit it both times. With a lap position, between these
# offsets after that crossing (index into the lap map's crossings) an island guide to the left falls back to the hold.
# Holding the heading was not enough (072123Z lap 2): the car went straight on between the V's arms, the right arm
# then bent left at T05 with the car on its left, outside the lane, and it hit the tunnel-2 pillar again. In this
# window the drive now also tells lane_cv to pass the V on its right (ISLAND_FORCE, via the cv-drive Preview), so the
# guide steers right of the apex wherever it first appears; the hold above stays as the fallback.
ISLAND_RIGHT = (1, 0, 14000)
# ISLAND_LEFT (2026-11-23, 114541Z lap 4 left the track after crossing 1): the mirror for crossing 1. Over ~110 passes
# since 11/03 its V was passed on the left (guide -1…-41) or straight on; lane_cv chose "right" (+45 throughout) only
# in 115857Z, 083742Z and 114541Z lap 4, which pushed the heading +10…+18° and the crossing hold then steered -24 back
# across the lane. Same window and mechanism as ISLAND_RIGHT, with the sides swapped.
ISLAND_LEFT = (0, 0, 14000)
# SIDE_RECHECK_ZONE (2026-11-20): lane_cv's SIDE_RECHECK is asked for from crossing 2 to 190.0k only (104149Z's
# mislabel ran 182.4-188.1k); everywhere else (112313Z: T07/T08 inner line relabelled left) the memory decides.
SIDE_RECHECK_ZONE = (1, 0, 20800)
# TUNNEL2_LEFT (2026-11-20, 100927Z lap 1 hit the tunnel-2 pillar at 185.1k): the pillar stands just right of the
# right line where T05 bends left (~184-185k). Speed (4512 at 184.46k against 4500 in 095555Z lap 1) and heading
# (-17.9 against -16.1° since 176k) matched the laps that got through, but on the same lap positions the right line
# and the pillar sat 20-35 px (of 320) further left in the picture: the car ran closer to the pillar, and as it turned
# left (-42°/s) its tail swept into it (yaw +68…+105°/s at the hit). From crossing 2 + lo to + hi the line following
# aims TUNNEL2_LEFT_BIAS % of half the lane to the left (faded in and out over TUNNEL2_LEFT_RAMP ticks); the island
# guide and the crossing hold (ISLAND_FORCE, ISLAND_RIGHT) are not shifted.
TUNNEL2_LEFT = (1, 9800, 17300)  # crossing index, from, to (ticks past it): 179.0k-186.5k, full from 180k to 185.5k
TUNNEL2_LEFT_BIAS = -25.
TUNNEL2_LEFT_RAMP = 1000.
# Descent after the shortcut: the lane narrows before the downhill while the car is still
# settling from the turn, and full speed down the slope throws it off the platform. For
# descent_ticks after the turn the wheels are held near descent_speed: PWM rises above 0
# only as far as needed on the flat (never above the set PWM) and falls to 0 when the
# slope speeds the car up. The firmware has no brake: PWM 0 lets the motors coast.
DESCENT_KP = .03         # PWM per tick/s off the target
DESCENT_KI = .08         # PWM per tick/s·s
# Slopes from the MPU6050 pitch (cv-drive/imu.py, nose up positive). Downhill anywhere:
# the same wheel-speed control towards descent_speed, but allowed to reverse up to
# brake_pwm, since coasting cannot slow the car on the slope (2026-10-30, by Bluetooth:
# 35 % reverse throttle, about PWM 90, holds the car still on the downhill). Uphill:
# PWM at least uphill_pwm, on top of the encoder climb compensation.
SLOPE_RELEASE = .5       # a slope state ends below this fraction of slope_deg (hysteresis)
# Braking on the slope decelerates the car, and an accelerometer reads deceleration as
# nose up: the downhill state could end mid-slope, or even turn into "uphill" and apply
# uphill_pwm on the way down (2026-10-30 run11: braked but surged). So a slope state
# only ends after its release condition has held for SLOPE_EXIT seconds, uphill is not
# allowed for UP_BLOCK seconds after a downhill, and braking never drives forward.
SLOPE_EXIT = .2
UP_BLOCK = 2.
# Crest of the downhill: the nose drops fast, but at slope_deg the car is already rolling
# down (2026-11-02 run 2: pitch +1.0 → −6.8 in 0.35 s at PWM 80, 1063 → 1299 tick/s, braking
# then overshot to 1486 and back down to 520). A drop of CREST_DROP·slope_deg within
# CREST_WINDOW that has already reached −CREST_DROP·slope_deg starts the downhill early;
# the brake feed-forward scales with the tilt, so it starts gently.
CREST_DROP = .5
CREST_WINDOW = .3
DESCENT_STUCK = .3       # below this fraction of descent_speed the downhill control may drive forward
# 2026-10-30 run14 log: entering the slope at 1840 tick/s, braking ramped to −90 and
# stopped the car dead, the gearbox held it, a forward push released it and gravity took
# it back to 1840 before braking caught up again; after that it held 750–880 tick/s at
# PWM ≈ −34. So braking starts from (and returns to, after a stop) the hold level learned
# while on target, with a stronger proportional term against overspeed.
# 2026-11-05 (the crest now carries lap_map CREST_SPEED and the slope brakes to descent_speed): on 462 slope samples
# of 24 runs (pitch below −13°) the wheels gained 72.5 tick/s² per PWM (SLOPE_PWM_ACCEL; PWM taken 0.1-0.3 s
# earlier), held 2600-2900 at −21…−24 (the default −0.4 gave −36 at the crest), and with 0.05 / 0.08 the speed swung
# 2400 ↔ 3300 every ~1.3 s at 2900 that day (070358Z), as a model of the loop with ~0.26 s of delay does. Now
# 0.035 / 0.025 (BRAKE_KI, the slow zone keeps DESCENT_KI), no integration while the output sits at a limit (it wound
# up to the PWM 0 limit after the crest dip), and the falling target's deceleration as feed-forward.
BRAKE_KP = .035          # PWM per tick/s over the target while braking (until 2026-11-05: .05)
BRAKE_KI = .025          # PWM per tick/s·s while braking (until 2026-11-05: DESCENT_KI .08)
BRAKE_HOLD = -.3         # initial hold level on the full slope, as a fraction of brake_pwm (run14: −34 of 90; −.4 until 2026-11-05)
SLOPE_PWM_ACCEL = 72.    # tick/s² per PWM of braking on the slope
# BRAKE_RELEASE (2026-11-18 05:41, 054140Z 61.74 s, the first run with lap_map SLOPE_HOLD 6500): the late brake took the
# car 4025 → 2983 by 24.4k (target 2900) as planned, then the output went to −11 and 0 — but in the firmware's dead
# band (|PWM| < 14) the motor only ramps 3 per 20 ms towards 0, so the −70 reverse went on ~0.45 s and the car sank to
# 1827 before the bend (T11 +0.29 s, T10-T11 −0.34 s). Against the direction the firmware steps 20 per 20 ms: while the
# estimated firmware PWM is still in reverse, an output that wants (almost) no brake is sent as MAP_COAST forward.
# 054721Z (61.34 s, with that): the reverse was released at 24.6k, but the car still sank 3041 → 1867 before the
# bend. (1) The wheel speed is a 0.25 s average, ~0.125 s late at −4500 tick/s²: at "3041" (target ~2900) the brake
# still sent −64. The proportional term now uses the speed BRAKE_LEAD ahead from its rate of change (clamped to
# ±BRAKE_RATE_MAX). (2) Released, the car only had PWM 0 on the slope (forward only when stuck or level), and at
# −12° the gearbox at 0 dragged it from 2554 to 1867 until the foot flattened at 25.4k. More than BRAKE_FORWARD_UNDER
# under the target the slope control may now drive forward, at least the target's flat feed-forward.
# .15 → .25 (2026-11-18 06:0x, 060558Z 60.30 s with CREST_SPEED 5000): the last brake went −67 from 23.2k, read 4265 at
# 24.1k (target ~4000) and released, and the car still sank to 3085 at the bend (min 2870, correction 83).
BRAKE_LEAD = .25
BRAKE_RATE_MAX = 6000.
BRAKE_FORWARD_UNDER = 300
SLOPE_SIN = math.sin(math.radians(17))  # the downhill reads about −17° on the IMU
# 2026-11-02 run log: on the flat floor the IMU read +1.6° (median; 90 % below 2.4°, max 3.1°),
# so at 2° the climb boost ran on 23 % of the flat driving (up to PWM 136) and pushed the car
# to 1596 tick/s on the platform just before the downhill crest.
CLIMB_TILT = 3.5         # with the IMU, the encoder climb boost needs at least this much nose up
# CREST_HANDOVER (2026-11-20, the user: faster from the climb to the shortcut): at the platform's top the pitch fell
# to 0.2° at 232.3k but the 'up' state lasted ~600 ticks more; the climb boost had stopped (pitch < CLIMB_TILT) and the
# lap map was off (slope set), so the base PWM 95 ran for ~0.35 s. From CREST_AFTER past the mapped climb (the ramp
# itself is ~10.5k) for CREST_SPAN, a nose already down hands the PWM to the lap map.
CREST_AFTER = 8000
CREST_SPAN = 6000
# Off again (2026-11-23, 102136Z fell off the platform at the shortcut): with the hand-over and the "platform top"
# straights zone the car reached the junction at 2901-3024 against 2593 (2542-2704 before both), the full-lock turn
# ended 33° short, the shortcut lane's gyro hold swung it at −100/+100 and it spun off; 125052Z lap 3 (2825) the same.
# On again (2026-11-23, the user: faster on the platform), without the "platform top" zone: 112145Z (off) took
# 2.68-2.72 s from the crest to the shortcut, the runs with it 2.30-2.68 s; the falls were slips that CREST_SYNC and
# SHORTCUT_LEFT_GONE now cover.
CREST_HANDOVER = True
# CREST_SYNC (2026-11-23): both platform falls at the shortcut (125052Z lap 3, 102136Z) came after the wheels slipped
# on the ramp: the climb took 3.96 / 4.61 s (normally ~3.0 s) and the climb-to-top step read 236.8k / 239.3k, while
# 39 other laps read 231.6-232.9k (median 232.3k). The position ran 4.5-7k ahead, so the map's junction (and its
# shortcut fallback) came that much early and the car turned off the platform before the shortcut. The step from
# 'climb' to 'top' is now a lap-map landmark "crest" (lap_map CREST_TOLERANCE).
UP_FULL = 10.            # degrees at which the full uphill_pwm floor applies (the ramp reads 10–12.5°)
# run16 log: at the foot of the ramp (pitch ~4°, steering at full lock) the wheels went from
# 1325 tick/s to 0 in 0.6 s while the climb boost rose at ~90 PWM/s; they stood still
# 0.5 s and broke free near PWM 200. A stalled car integrates CLIMB_STALL times faster.
CLIMB_STALL = 4.
# Foot of the ramp with the lap map: the map holds the approach at the mapping lap's speed (1060-1590
# tick/s) with 66-94 PWM, and the climb boost waits for CLIMB_TILT. 2026-11-03 (corner 1.35) the car
# reached the lip at full right lock and 1121 tick/s, pitch 1.8°, was at 0 within 0.4 s, and the map's
# PI took 0.8 s to its limit of 183 (feed-forward + MAP_TRIM): it stood still 0.5 s until the pitch
# passed CLIMB_TILT and the climb boost took it up; two earlier runs crawled the lip at 730-990 tick/s.
# Near the mapped climb, wheels below FOOT_SPEED hand the PWM to the climb boost at once, without the
# pitch condition, until they are back above FOOT_RELEASE or the car leaves FOOT_ZONE. Replayed on five
# runs it starts only at the lip (−1.7k, −1.5k, +1.1k, −2.5k off the mapped climb; once already climbing).
FOOT_ZONE = (-2500, 2500)  # ticks around the mapped climb (the lip came −1.9k…+1.7k off it in three runs)
FOOT_SPEED = 1000          # tick/s (the curve before the foot: 1335-1650 in the last two runs)
FOOT_RELEASE = 1500
# The car reaches the lip 22-23° short of the ramp's heading in all of the last four runs (full right
# lock), nearly stops (105-437 tick/s), and the boost then went to 255 with the wheels still at full lock:
# 460 → 2540 tick/s in 0.3 s, yaw up to 57-60°/s, 12° past the ramp's heading and steered back at −92
# (2026-11-03, user: stuck for a moment, then out wide and back, a lot of time lost). A stalled car moved
# at PWM 182 (11:45 run): at the foot the boost stops at FOOT_PWM, and once the wheels turn faster than
# CLIMB_FREE_SPEED of climb_speed the boost keeps at most CLIMB_FREE PWM over the slope floor.
FOOT_PWM = 210
CLIMB_FREE_SPEED = .4
CLIMB_FREE = 40
# The cap is for the lip only. 2026-11-04 (79.1 s) it held the whole climb at PWM 205 (uphill_pwm 165 + 40):
# 2100-2450 tick/s against climb_speed 2500, 4.9 s from the foot to the crest. Once the car is on the ramp
# proper (no foot stall or ramp hold, nose up CLIMB_OPEN° or more) the boost may use all of climb_pwm, and
# over the target it bleeds off (CLIMB_RELEASE) instead of dropping to the slope floor at once.
CLIMB_OPEN = 7.
# At the lip the left front wheel is off the ground (the ramp's shape, the user 2026-11-03): the full right
# lock vision asks for does nothing until the car climbs, then all of it acts at once (yaw 50-60°/s) and the
# car swings 12-15° past the ramp, vision steering back at −50…−92 (13:45 run: 56.3-57.5 s). At the stall
# (the FOOT_ZONE trigger) the ramp's heading was 23.2° ± 0.8° right of the car's in all of the last five
# runs, so from there the car steers on the gyro to that heading (HEADING_GAIN, yaw-rate damping YAW_DAMP,
# up to DASH_STEER_LIMIT): moderate while the wheel is off the ground, easing off as the car turns. Vision
# steers again once the car is lined up (RAMP_LINED: degrees off, °/s of yaw) or RAMP_HOLD ticks later.
RAMP_TURN = 23.2
# The car stalls at the lip no longer (2026-11-04: 1083-1227 tick/s with the nose coming up in the last four laps),
# so the hold never started: vision went to full lock (127) with the left front wheel off the ground, and steered
# back −30…−72 once on the ramp (T09→T10 +0.1 s; the two laps with a stall hold: −25 / +10). Without a stall it
# starts when the nose first comes up to CLIMB_TILT near the mapped climb: at that moment the ramp's heading was
# +17.6…+22.4° (median 19.4°) right of the car's in those four laps.
# 2026-11-06 (092649Z went off the ramp's left side; the user agreed): over 13 laps the heading from the lip to the
# ramp's own (its straight part, 225.5-228.5k) took +13.5…+34.2°, median ~25°, so 19.5 left the hold aiming ~5° left
# of the ramp; that lap the car reached the lip on the left and the hold kept it there for 77 frames.
RAMP_TURN_LIP = 25.
# RAMP_MAP (2026-11-23, 115818Z: the user stopped lap 6, the car on the ramp's right line): a fixed 25° from the lip
# over-turned whenever T08 had already turned the car further (slow at the lip, ~1900 tick/s at full lock): those laps
# (L2/L3/L6, 112145Z L1) needed +9…+16° and ran up the ramp at a correction of −30…−57. The ramp's heading follows the
# lap map instead: the gyro's offset from the mapped heading over RAMP_MAP_REF (the tunnel-2 straight, before the combo
# changes the line) plus the mapped heading at RAMP_MAP_AT and RAMP_MAP_BIAS. Over the 42 centred laps of 11/20-11/23
# that predicts the ramp's heading at ±3.2° (lip + fixed turn: ±6.0°); it would have turned 9-14° in those laps and
# 23-24° in the centred ones. Without RAMP_MAP_MIN samples it falls back to RAMP_TURN_LIP; at most RAMP_MAP_TURN.
RAMP_MAP_REF = (176000, 186000)
RAMP_MAP_AT = 227500
RAMP_MAP_BIAS = -5.5
RAMP_MAP_MIN = 10
RAMP_MAP_TURN = (8., 35.)
RAMP_LINED = (3., 10.)
RAMP_HOLD = 4000
# Turn units per degree off the ramp and per °/s of yaw. A sketch of the climb (wheel 10 % effective for
# 0.4 s, then 0.43 °/s per turn unit as logged at full lock) lines up in 2.3 s at the crossing hold's 3 / 0.7,
# drifting ~660 ticks sideways on the ramp; 6 / 0.6 lines up in 1.2 s (~320 ticks), neither past the ramp.
RAMP_GAIN = 6.
RAMP_DAMP = .6
# Vision lagged the swing by ~0.3 s (13:45: correction +78 → +32 while the car was already past the ramp's
# heading): it takes over only once its own correction agrees, within ±RAMP_VISION %.
RAMP_VISION = 30.
# 2026-11-04 05:00 (4300/1.60, 71.5 s) the car came out of T08-T09 faster and reached the lip further left: the
# hold lined it up at 222.96k, but vision read +58…+68 (the video: the car drifting onto the left line) until
# RAMP_HOLD ran out at 225.47k, then took over at full right lock (127) at 2500 tick/s: the car swung to the
# ramp's right edge, back at −98, and fell to 1810 (T09→T10 +0.35 s). Once lined up, the hold's heading now
# leans towards the lane vision sees (like the shortcut's centre dash, DASH_LATERAL): RAMP_BIAS° per % of
# correction, at most RAMP_BIAS_MAX°, faded by the yaw rate (DASH_BIAS_YAW), so the gyro brings the car back
# to the middle and vision takes over below RAMP_VISION; RAMP_HOLD leaves room for that before the crest (+10k).
# 2026-11-05: the car came out of T06-T09 wide (vision at +100 for 19-31 % of that stretch in four runs), reached the
# lip on the left, and on the ramp the pull to the middle (+6.6°) took the correction only from +70 to +22…+35 by
# 228.8k, close to the left guardrail (the user stopped it): 0.15° / 8° → 0.25° per % and at most 12°.
RAMP_BIAS = .25
# 12 → 20 (2026-11-06): the good laps held 11-15 frames with at most 3 at a correction over 60; the three that went off
# (084038Z, 085319Z, 092649Z) held 39-77 frames, 11-58 of them over 60, the car at a line while the hold leant ≤ 12°.
RAMP_BIAS_MAX = 20.
RAMP_HOLD_BIASED = 6500
# RAMP_EDGE (2026-11-20, 102513Z lap 2 stalled against the ramp's right edge at 225.5k): the hold turned the car
# 25° at the lip (221.8k), but it kept drifting right; once lined up at 223.7k vision was already at −45 and grew to
# −58…−84 (right line only), so vision never took over (RAMP_VISION) while the lean (≤ RAMP_BIAS_MAX, faded by the yaw
# and gone on the frames without lines) took the steering −89 → −4 → −100. The wheels went up the edge (pitch 7 →
# 12°, 3214 → 2424 tick/s) and the car stopped at 230.1k at PWM 255; the video shows it pressed against the right
# edge. Like the three laps that went off on 2026-11-06 (the car held at a line). Past the lip's swing (RAMP_EDGE_AFTER
# ticks and the yaw under RAMP_EDGE_YAW °/s) vision takes over as soon as its correction reaches ±RAMP_EDGE %.
RAMP_EDGE = 55.
RAMP_EDGE_AFTER = 1500
RAMP_EDGE_YAW = 20.
HOLD_BAND = 250          # tick/s around the target in which the hold level is learned
# Position-based speed (cv-drive/lap_map.py): on the flat, with a confirmed lap position, PWM
# follows a target wheel speed from the lap map instead of the fixed PWM: map_speed on straights,
# corners limited by the map's lateral acceleration × map_corner², braking ahead at map_decel.
# Climb, downhill, slow zone and shortcut turn keep their own control. map_speed 0 = off.
MAP_KP = .03             # PWM per tick/s off the target
MAP_KI = .06             # PWM per tick/s·s
MAP_TRIM = 60.           # most PWM the integral may add or take
MAP_BRAKE = 40           # (reverse for corners is off since 2026-11-18 04:3x: MAP_COAST)
# tick/s over the target before braking starts (MAP_BRAKE_SPAN; 300 until 2026-11-18 04:2x, then 150). 0 since 2026-11-18
# 06:2x (the user: T03-T04 not smooth and slow; goal a steady 58.5 s): with MAP_LEAD and MAP_SLEW the output settles
# where the prediction sits inside the band, so 150-450 over was where it held — T03 entered at 4179-4911 against
# 3690, ran on the outer line with correction 100 for 1.5 s, swung inside, straightened (yaw −8°/s at 150k) and turned
# again for T04. 060558Z, which happened to brake to 16 there (4092 at 143.2k), took T03-T04 at a steady 56-95.
MAP_BRAKE_OVER = 0
# 2026-11-03 (94.5 s): accelerating from far below the target the integral wound up to its limit and
# the car overshot (start 3649, after the downhill's bend 3829 against 3000), and over the target the
# 0.03 PWM per tick/s hardly slowed it (corner entries 430-590 over, the descent's crest 1120 over).
# The integral now learns from the error clamped to ±MAP_BAND (it still finds a steady offset, at a
# bounded rate), and beyond MAP_BRAKE_OVER over the target the proportional term is MAP_KP_OVER.
MAP_BAND = 400
# Scrub at large steering angles (2026-11-04 06:32, the first run with pwm_table): into the ramp's foot at full lock
# the PWM was 85-97 with the integral now near 0 (118-125 before, with +25-30 left over from the straights), the car
# went 1823 → 1041 tick/s and stalled at the lip (600). Its deceleration there means ~27 PWM more for a steady speed
# at full lock than the flat curve: MAP_STEER_DRAG per turn unit beyond MAP_STEER_FROM (relative to the trim).
MAP_STEER_FROM = 60.
MAP_STEER_DRAG = .4
# ...but not while slowing for a corner (2026-11-05, two runs off at T03): braking from 5000 the car stayed ~450 over
# the curve (143.2k: 4333 against 3763), vision steered hard to save the corner and the scrub term added 5-19 PWM
# right then. It fades out as the car gets over the target: full at the target, none MAP_STEER_OVER above it.
MAP_STEER_OVER = 300
# Over the target by more than MAP_BRAKE_OVER the proportional term was 0.12 per tick/s; 0.18 since 2026-11-05 (same).
MAP_KP_OVER = .18
# MAP_TABLE_REFIT (2026-11-20, 120517Z: the crossing-1 cap at 6000 held nothing, 6230-6360 at PWM 213-243): the
# lap-map pwm_table (from before the battery voltage was raised) put 255 at 5200, so every target over 5200 fed 255 and
# MAP_LEAD's prediction read PWM 240 as a steady ~5000, i.e. the car about to slow down, and kept the throttle open; the
# same overshoot ran T04→T05 at ~5500 against 5000 and T07's exit ~450 over. Refitted above 3000 from six runs that day
# (steady frames: |accel| < 250, |turn| < 35, flat): 3400 → 102, 3900 → 126, 5100 → 180, 5600 → 209, 6100 → 224,
# ~6500 at 255. Up to 3000 (T09, T10, the shortcut's 2600) the table is as before.
# Real braking for corners (2026-11-18, 040801Z 66.44 s; the user: push the lap under 60 s): on the flat the reverse
# floor was never reached — in both 040801Z and the 63.654 lap no corner had a sample at PWM ≤ 0. Over the target the
# feed-forward of the corner's speed (T03 3000 → 115) kept the PWM at 60-120 (deciles 72-177), the car slowed only
# ~1000-1400 tick/s² and entered every corner over its target (T01 +351, T05 +521, T06 +517 at entry, up to +774
# inside; the 4804 entry that left T03 on 11/06 was the same). Beyond MAP_BRAKE_OVER the output now blends from the
# normal PWM to the reverse floor, fully at MAP_BRAKE_SPAN further over, and the floor is MAP_BRAKE (at most brake_pwm).
# The firmware's ramp through 0 still costs ~0.25 s per reversal. With corners entered at their target the same corner
# speed needs a higher map_corner, and braking that can follow allows a higher map_decel (simulated with the 040801Z
# map: 1.58 / 2000 ≈ 63.4 s, 1.7 / 2500 ≈ 61.6 s at the present top speed of ~4900 tick/s).
MAP_BRAKE_SPAN = 300
# MAP_COAST (2026-11-18 04:3x, 042509Z 68.45 s with reverse −80 at 1.58 / 2000): every reversal surged and then
# collapsed. The firmware ramps 20 PWM per 20 ms towards 0 when the direction changes and then 10 per 20 ms, so from
# 191 to −80 took ~0.35 s (T03 145.3k: the wheels went on 3138 → 3656 under "−80"), and back from −80 to ~200 forward
# ~0.5 s, during which the car at full lock sank 2701 → 481 (T03), 2991 → 742 (T07), to 153 in T08 (the encoders never
# ran backwards: it was the drive missing, not wheel spin). Braking now never changes direction: the blend goes to
# MAP_COAST forward. The firmware's dead band is |throttle − 128| ≤ 6 (PWM < 14), and in it (dir 0) the motor only
# ramps down 3 per 20 ms, so the coast level stays above it. Forward-to-forward the firmware steps 10 per 20 ms.
MAP_COAST = 16
# MAP_LEAD (2026-11-18, 043252Z 64.35 s; the user: add the prediction): with MAP_COAST the T06-T08 speed still swung
# around the target with a ~1.3 s period — the PWM fell to 16 and the wheels went on 0.2 s (up to +1053/+1187 over),
# then the release came only ~50 over and the car sank ~600 under (T06 2585 against 3230). The firmware steps the PWM
# 10 per 20 ms (230 → 16 takes 0.43 s) and the wheel speed is a 0.25 s average. The braking and proportional terms now
# use the speed predicted MAP_LEAD ahead, against the target where the car will be then: the firmware's ramp is
# replayed from the commands sent (_firmware_ramp) and the car follows the steady speed of that PWM (pwm_table read
# backwards) with time constant MAP_TAU. Fitted on 043252Z + 040801Z (flat, no slope/ramp/shortcut): 0.35 s ahead
# the mean error is 108 tick/s against 239 for "no change" (0.25 s: 95 against 182); τ 1.0-1.5 all within 5%, a
# steering-drag term did not help. 0 turns the prediction off.
# Held PWM, not the last command (2026-11-18 04:48, 044807Z 64.02 s): predicting with the last command ramped in made
# the output alternate every step — after a 16 the prediction fell (T06 vp 3907 at v 4684), the next step sent ~140,
# whose prediction rose again (4626), so 16 / 140 / 16 … (T06-T08); the firmware averaged it to ~80 and the corners
# were still entered 510-828 over. The prediction now holds the firmware's estimated present PWM, which moves only
# 10 per 20 ms and does not depend on the command being chosen; on 043252Z + 040801Z it is also closer (0.3 s ahead:
# 91 tick/s mean error against 111 with the ramp and 211 for "no change").
MAP_LEAD = .3
MAP_TAU = 1.2
# MAP_TAU_DOWN (2026-11-23, the user: T03 taken well on one lap, wide on the others): MAP_LEAD's car slowed towards the
# PWM's steady speed with MAP_TAU, but lifting from 5000-6500 the logs (≈4000 half-second windows, eight runs) gave
# time constants of 2.7-4.6 s (median per 500 tick/s), 4× slower than the model: the prediction read the car as
# already slowing, the braking share stayed off, the PWM alternated ~100/160 and T03 was entered 230-380 over 5000 (the
# best lap 5111 at 144k, the others ~5250). Slowing at MAP_TAU_DOWN_FROM or more the model now uses MAP_TAU_DOWN;
# under it (T09, T10, the ramp's foot) and when speeding up it is as before.
# Back to MAP_TAU after one run (100113Z): the lift now came at T03's turn-in (PWM 16-73 at 144.4-145.2k, 5114 → 4425 in
# about a second with the car already wide at +86…+100), the yaw went to +66°/s, the lines were lost at 147.6-149.1k
# and the car hit at 149.3k.
MAP_TAU_DOWN = 1.2
MAP_TAU_DOWN_FROM = 3500
# MAP_SLEW (2026-11-18 06:1x, 061145Z 60.43 s; the user: limit the throttle changes): braking for T03 the output still
# alternated step by step (16 → 156 → 16 → 36 → 157 …, four runs alike). The firmware PWM moves ~25 per 50 ms step,
# which moves the held-PWM prediction by ~380 tick/s, across the whole 150-450 braking band; so each step undid the
# last, and how much the firmware averaged out of it varied — T03 was entered at 4092 in 060558Z and 4901 in 061145Z
# against the same targets (T03 −0.48 s, then T04 +0.37, T04-T05 +0.18). The output is now kept within MAP_SLEW of the
# estimated firmware PWM: the firmware cannot follow faster anyway (10 per 20 ms), so the response is the same, but
# a flip of the decision moves the firmware only a step's worth instead of averaging a 16 / 160 square wave.
MAP_SLEW = 40
# MAP_TABLE (2026-11-04, 4900/1.60, 66.2 s): the affine feed-forward (40 + 0.02768 × speed, fitted at PWM 80-130)
# is right below ~3600 tick/s, but the motor runs out of speed above 4000: steady PWM 171 at 4300, 196 at 4625,
# 230 at 4875 (on target, low steering, three runs each), against 161, 168, 175. The integral made up the +50 on the
# straights and the braking restore carried it into the corners: T01 ran 300-390 over its 2874 for the whole corner,
# T07 entered 1069 over 2862 and stayed 280 over (both "at full lock" partly for that). lap-map.json pwm_table holds
# the measured curve (interpolated; 255 ≈ 5200 tick/s), and the integral does not wind up while the PWM is at 255 or
# at the brake floor: near the top speed the car takes long to reach the target and the error stays positive. A
# first-order model with this curve as the car (the old way: T01 3159, T06 3760, T07 3224, integral +58 on the
# straight, as seen) tracks the corners' targets with it (T03 2554/2567, T06 3889/3892, T07 3110/3120, integral +3).
# 2026-11-04 (3700/1.60, 79.1 s): braking into the big right corner (target 3488 → 2567 over 4k ticks)
# the integral learned from the 200-640 tick/s overspeed and fell by ~19 PWM; at the corner's target the
# PWM was 81 against a feed-forward of 111 and the car sank to 2159 (min 2584 / 2784 against 2711 / 2862
# in the two other corners). Holding the integral while the target fell did not work (04:23, 4000/1.60:
# the target steps once per 1k-tick bin, so between steps it learned on, and 03 still sank to 2236 against
# 2567); latching the hold for the whole braking left the braking to the proportional terms, and a
# first-order model of the car (fits the old behaviour: 2289 in 03) then entered 07 ~200 over its target.
# So the integral still helps to brake, but once the car is down to the corner's target (or the target
# rises again) it returns to at least its value from before the braking (model: 03 2555-2566, 04
# 2562-2565 for time constants 1-2 s; 06→07 brakes twice and enters 07 40-170 over: 07's scale is 1.0).
# During a figure-8 crossing hold the car drives blind: the target never rises above the wheel
# speed at the start of the hold (2026-11-02: the map asked 3000 inside the second hold of
# crossing 2 and the car reached 3544 tick/s with the steering locked).
# The hold-speed cap continues for POST_HOLD ticks after the hold ends: 2026-11-03 (corner 1.25) the
# crossing-2 hold ended at 179.9k with only the left line in view, the single-line estimate steered
# right (+55) into the left-hand curve while the map, now off the hold, asked 3000 and the car went
# from 2150 to 3100 tick/s and left the track at 182k.
POST_HOLD = 3000
# Steering at speed (config steer_ref, 0 = off): above steer_ref the steering output is scaled by
# steer_ref / speed, so a correction turns the car per second as it would at steer_ref (the yaw
# response grows with speed). √(steer_ref / speed) (0.82 at 3000) was not enough: 2026-11-03 at
# 3000 the straight after crossing 1 swung −49…+77 with a 1.7 s period and ±40°/s yaw, growing. At 3000 tick/s with gain 2.0 the straight at 132-141k swung the steering
# −55…+67 and the yaw ±30°/s; the same stretch at ~2000 held ±15.
# Lap timing on the camera (lane_cv timing_sensor): the user's timer starts when the car passes the
# sensor on the straight before crossing 1, so runs now start further back, on the straight after the
# downhill's curve (lap-map.json "start" 55k; 58.5k since 2026-11-05: in 11 runs the first sensor pass moved the
# position on by +1.0…+5.8k, median +3.4k, and the two runs that missed the sensor braked for T01 ~2-3k late and
# ran wide there), and pass it at speed. Each time the bumper hides it is a
# lap mark (the first starts the clock) and a lap-position landmark ("sensor" 76.2k: two runs from the
# old start line hid it at 76.19k / 76.16k; one lap later the position was 2.2k ahead). A pass counts
# within SENSOR_ZONE of the mapped sensor, before a run's first pass within SENSOR_FIRST_ZONE (the start
# is only assumed: from the old start line the position is 19k behind there).
# START_SLACK (2026-11-18 05:03, 050320Z; the user: the first run went off at T01): with no sensor pass the position is
# only the assumed start (lap-map.json "start"), and where the car really stands varies. 050320Z and 043214Z both
# missed the sensor and both left T01 the same way: at 79.4k / 80.0k (map) the right line ran out of view, vision
# asked +100 (correct: the road was already turning right), but at 4900-5000 tick/s the steer_ref scaling allowed only
# 33-50 and the car ran straight over the outer line. A run that saw the sensor (050346Z) reached the same view at
# ~87.5k: the position was ~8k behind. Until a landmark has synced the position (tracker.synced None) the target is
# also taken START_SLACK further on, so the car brakes for T01 as if it were that far ahead. Cost when the sensor is
# seen: from ~74k to the sensor at 76.2k the target dips a little (T01's braking starts ~83k at 1.65 / 1500).
# 2026-11-23 (092037Z ran off at T01 after a start without a sensor sighting; the user: the start line not seen
# again?): over 30 runs the sensor sync moved the position by 2.3-16.8k, i.e. the car was placed at 60.8-75.3k (mostly
# 74-75k) while the lap map assumed 58.5k; unsynced, the position stayed ~13k behind and the car met T01 at straight-
# line targets. lap-map "start" is now 71000 (START_SLACK still reaches 80k; SENSOR_FIRST_ZONE accepts the sensor).
START_SLACK = 9000
# START_UNSYNCED_STEER (2026-11-23, 121625Z / 121800Z; the user: T01 and T03 bad on both start laps): placed at
# ~58.6k (sensor seen 4.9-5.0 s in, the position then moved back 11.6k) the assumed 71000 put the map's T01 under a
# car still on the straight: the curvature feed (+2…+11) and the yaw damping's mapped yaw rate turned it right at
# +15…+19 just before the sensor, and it came to the real T01 right of the lane centre (approach correction −10/−11,
# later laps −6…+7). Until a landmark or sync has set the position (tracker.synced None) neither steers from the map;
# the braking keeps START_SLACK.
START_UNSYNCED_STEER = False
RESUME_MAX_MOVE = 20000  # RESUME: encoder ticks moved while stopped beyond which the step is dropped
# AUTO_REARM (2026-11-23, the user: stopping should not mean reconnecting before start / resume): a stop sends "!" and
# the firmware locks (state 0) until a new control session; that used to wait for "重新就緒". Now, once the car reports
# the lock AUTO_REARM_DELAY s after any stop other than the operator's UART disconnect, the drive renews the session
# itself (the same disconnect + connect as rearm). No PWM is sent until "開始" or "繼續". Gives up after AUTO_REARM_WAIT.
# A UART error (not an operator disconnect) is retried every AUTO_CONNECT_RETRY s.
AUTO_REARM_DELAY = .5
# SPRINT (2026-11-24, the user: a straight-line start for the referee's speed test, timed at the start sensor): started
# with sprint (race start "直線衝刺"), the drive commands SPRINT_PWM from the first step (the firmware itself ramps 10 PWM
# per 20 ms, ~0.5 s to 255), steering stays the usual vision steering (map steering is off until the sensor syncs the
# position, START_UNSYNCED_STEER), and the map speed / start braking are skipped. SPRINT_PAST ticks after the first
# sensor pass (through the timing gate) it brakes in reverse at SPRINT_BRAKE_PWM until the wheels are under
# SPRINT_STOP_SPEED, then stops (the user: straight only, not on to T01; coasting from ~6500 needs ~12k ticks, T01 is
# 11.7k past the sensor). Without a sensor pass it brakes SPRINT_MAX ticks from the start: the 2026-11-24 start at the
# head of the straight (~49k) had the sensor 27.3k ticks on (encoders a +27.5k, b +27.1k) and T01 ~38.6k on.
# LAUNCH (2026-11-24, the user: the throttle lags at the start while the others go as the light goes out): for
# CLIMB_DELAY after a start neither the map speed nor the climb boost acts, so the car sat at the base PWM (95) for
# 1.0 s (race start 11:22: firmware PWM 94 at 0.23 s, 95 until 1.05 s, 255 only at 1.41 s). A start (not a resume)
# now commands LAUNCH_PWM in that window; past it the map speed takes over as before. It ends early once the wheels
# reach LAUNCH_CAP. The firmware's own ramp (10 PWM per 20 ms, ~0.5 s to 255) is unchanged.
LAUNCH_PWM = 255
LAUNCH_CAP = 5000
SPRINT_PWM = 255
SPRINT_PAST = 300
SPRINT_MAX = 29000
SPRINT_BRAKE_PWM = 150
SPRINT_STOP_SPEED = 400
# RESUME_SOFT (2026-11-23, the user: after 繼續 the car need not be pushed that hard, its attitude is unknown): the map's
# target speed starts at RESUME_SOFT[0] tick/s and rises linearly to the map's own (each spot's) over RESUME_SOFT[1] ticks driven
# since the resume (~2 s); corner braking still applies (the lower of the two). The lap position, read from the
# encoders, is not affected. A fresh 開始 is unchanged.
RESUME_SOFT = (2200., 8000.)
AUTO_REARM_WAIT = 5.
AUTO_CONNECT_RETRY = 3.
# HEADING_SYNC_T01 (2026-11-23, the user: a way that does not depend on seeing the start line): over 63 laps the
# heading had turned 10° right of the start straight's mean at 89.9-90.7k (median 90265, sd 190), steadier than the
# sensor. lap-map heading_syncs "T01" (ref 62-82k, window 82-102k, tolerance 13000 for the 60.8-75.3k placements)
# with "unsynced_only": it acts only while no landmark or sync has set the position in this run, so a lap that saw
# the sensor (or any later lap) is never moved by it.
SENSOR_ZONE = 15000
SENSOR_FIRST_ZONE = 30000
LOG_LENGTH = 7200        # run log entries (~6 min at the 20 Hz command rate: two full laps for mapping)
PAST_LOGS = 3            # earlier runs kept (2026-11-02: the near fall was overwritten by the next run)


def _firmware_ramp(pwm, command, seconds):
    """PWM the firmware drives `seconds` after `pwm` with `command` held (car2 UART tick(): every 20 ms, in its dead
    band |PWM| < 14 3 towards 0, against the direction 20 towards 0, else 10 towards the command; MAP_LEAD)."""
    if abs(command) < 14:
        rate, goal = 150., 0.
    elif pwm*command < 0:
        rate, goal = 1000., 0.
    else:
        rate, goal = 500., float(command)
    step = rate*seconds
    return min(goal, pwm+step) if pwm < goal else max(goal, pwm-step)


def _delta(value, reference):
    """Signed change of a modulo-2^32 encoder counter."""
    return ((value-reference+2**31) & 0xffffffff)-2**31


class DevelopmentDrive(AutoDrive):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._steering_sample = None
        self._development_control_mode = "stopped"
        self._startup_trace = []
        self._trace_started_at = None
        self._straight = None  # encoder reference (or mapped-heading offset) while holding a crossing
        self._heading_diff = deque()  # (travel, gyro heading − mapped heading, gyro heading) for the hold offset
        self._hold_was = self._hold_near = False  # lane_cv crossing hold last step / started in a zone
        self._trim = TRIM_INIT  # steering for zero yaw, learned on straights
        self._yaw_expected = None  # mapped yaw rate at the last vision step (logged)
        self._lean_term = None     # LEAN_SPEED: the lean term the steering got (logged as lt)
        self._curve_ff_turn = 0.   # CURVE_FF turn units in the last vision steering (logged as ff)
        self._straight_integral = 0.
        self._encoder_log = deque()
        self.wheel_speed = None  # mean of both wheels, encoder ticks per second
        self._climb, self._climb_time = 0., None
        self._foot = False           # stalling at the foot of the ramp: climb boost without the pitch (FOOT_ZONE)
        self._ramp_hold = None       # dict(heading, at): gyro steering from the stall onto the ramp (RAMP_TURN)
        self._ramp_done = False      # the hold has been started on this pass of the foot
        self._ramp_ref, self._ramp_ref_in = [], False  # RAMP_MAP: gyro − mapped heading over RAMP_MAP_REF
        self._ramp_phase = None  # None → climb → top → turn → None (next lap)
        self._ramp_mark = None   # encoder (a, b) at the crest or at the start of the turn
        self._ramp_travel = 0.
        self._right_only, self._shortcut_frame = 0, None
        self._dash = None            # recent consecutive (captured_at, row) sightings of one dashed line
        self._dash_seen = self._dash_predicted = None
        self._shortcut_cue = None    # what started the last turn: dash / left_end / start
        self._dash_rearm = 0         # dash mode: ticks needed before a trigger (0 until a turn)
        self._post_turn = None       # encoder (a, b) where the last shortcut turn ended
        self._dash_follow = None     # same, while the dashed centre line is followed (DASH_FOLLOW)
        self._dash_last = None       # (captured_at, correction, dash_near) of the last frame that saw it
        self._dash_heading = None    # the shortcut lane's heading (the turn's target), None without the gyro
        self._dash_lateral = 0.      # dash_near steered on now (DASH_GAP), 0 without the line
        self._dash_integral, self._dash_time = 0., None  # DASH_KI
        self._dash_target = None     # heading steered to (logged)
        self._steer_log, self._steer_sum, self._steer_at = deque(), 0., None  # recent (ticks, turn·ticks)
        self._turn_ticks = None      # distance of the shortcut turn in progress
        self._heading_log = deque()  # (ticks since run start, heading) for the approach heading
        self._steer_travel = 0.
        self._turn_heading = None    # (approach heading, direction ±1) of a gyro-measured turn
        self._run_mark = self._climb_mark = None  # encoder (a, b) at the run start / last uphill
        self._descent = None         # encoder (a, b) where the descent zone started
        self._descent_travel, self._descent_level, self._descent_time = 0., 0., None
        self.imu = None              # cv-drive attaches its MPU6050 reader
        self.lap_map = None          # cv-drive attaches a lap_map.LapTracker when lap-map.json exists
        self._lap_pos = self._map_target = None
        self._map_level, self._map_time, self._map_prev = 0., None, (None, None, False, False)
        self._map_saved = None  # map integral before the current corner braking (MAP_KP_OVER comment)
        self._sync_state, self._sync_log = {}, []  # HEADING_SYNC per lap-map item / (run s, name, position before)
        # firmware PWM estimate and the predicted wheel speed (MAP_LEAD)
        self._fw_pwm, self._fw_cmd, self._fw_time, self._map_predicted = 0., 0, None, None
        self._hold_speed = self._hold_end = None
        self._pitch_zero = None      # pitch read standing at the start of the run
        self._pitch_raw = None       # IMU pitch before the slope-zone check (logged)
        self._slope = self._pitch = self._braking = None
        self._slope_exit = self._down_ended = None
        self._pitch_history = deque()  # (time, pitch) over CREST_WINDOW
        self._brake_hold, self._brake_stuck = None, False  # hold level is kept between runs
        self._sensor_count = None    # lane_cv's sensor pass counter at the last step of this run
        self._lap_marks = []         # (frame time, seconds into the run) of each sensor pass
        self._sensor_event = None    # frame time of a pass not yet given to the lap tracker
        self._run_log = deque(maxlen=LOG_LENGTH)
        self._past_logs = deque(maxlen=PAST_LOGS)  # earlier runs; a restart must not erase a failed run
        self._run_started_wall = None  # epoch seconds of the current/last run start (exports)
        self._run_firmware = None      # firmware version the current/last run started with
        self.message = "研發模式：連接 UART 後即可手動開始，不檢查車道起步條件。"

    def _descent_pwm(self, base, now):
        """PWM inside the post-shortcut descent zone, or None outside it."""
        r, mark = self.received, self._descent
        if mark is None or not r or not self.config.get("descent_speed"):
            return None
        self._descent_travel = (abs(_delta(r["encoder_a"], mark[0])) + abs(_delta(r["encoder_b"], mark[1])))/2
        start = self.config.get("descent_start", 0)
        if self._descent_travel < start:
            self._descent_level = float(base)  # normal speed until the zone, then slow from here
            return None
        if self._descent_travel > start+self.config["descent_ticks"]:
            self._descent = None
            return None
        if self.wheel_speed is None:
            return self._descent_level
        error = self.config["descent_speed"]-self.wheel_speed
        dt = 0. if self._descent_time is None else min(.1, now-self._descent_time)
        self._descent_time = now
        self._descent_level = max(0., min(base, self._descent_level+DESCENT_KI*error*dt))
        return max(0, min(base, round(self._descent_level+DESCENT_KP*error)))

    def _update_slope(self):
        """"up", "down" or None from the IMU pitch, with hysteresis; None without an IMU."""
        imu = getattr(self, "imu", None)
        pitch = imu.current_pitch() if imu else None
        if pitch is not None and self._pitch_zero is not None:
            pitch -= self._pitch_zero
        self._pitch_raw = pitch
        zone = self._slope_zone()
        if pitch is not None and zone is False:
            pitch = 0.
        # only the slope of that zone: a hard turn before the ramp read −4.3° and the crest rule
        # braked for a "downhill" at 211.9k inside the climb zone (2026-11-03)
        if pitch is not None and ((zone == "up" and pitch < 0) or (zone == "down" and pitch > 0)):
            pitch = 0.
        limit = self.config.get("slope_deg", 5)
        now = self.clock()
        history = self._pitch_history
        while history and now-history[0][0] > CREST_WINDOW:
            history.popleft()
        if pitch is None or not limit:
            self._slope, self._slope_exit = None, None
            history.clear()
        elif self._slope is None:
            blocked = self._down_ended is not None and now-self._down_ended < UP_BLOCK
            crest = (pitch <= -CREST_DROP*limit and history
                     and max(p for _, p in history)-pitch >= CREST_DROP*limit)
            self._slope = ("up" if pitch >= limit and not blocked else
                           "down" if pitch <= -limit or crest else None)
        elif abs(pitch) < SLOPE_RELEASE*limit or (pitch > 0) != (self._slope == "up"):
            self._slope_exit = self._slope_exit or now
            if now-self._slope_exit >= SLOPE_EXIT:
                if self._slope == "down":
                    self._down_ended = now
                self._slope, self._slope_exit = None, None
        else:
            self._slope_exit = None
        if pitch is not None:
            history.append((now, pitch))
        self._pitch = pitch
        return self._slope

    def _slope_zone(self):
        """"up" / "down" near a mapped slope, False elsewhere, None without a confirmed lap position."""
        if self._lap_pos is None or self.lap_map is None:
            return None
        lap, marks = self.lap_map.lap, self.lap_map.data["landmarks"]
        for name, (lo, hi), zone in (("climb", UP_ZONE, "up"), ("descent", DOWN_ZONE, "down")):
            for p in marks.get(name, []):
                if lo <= ((self._lap_pos-p+lap/2) % lap)-lap/2 <= hi:
                    return zone
        return False

    def _brake_pwm(self, base, now):
        """Downhill: wheel speed towards _descent_target, reversing up to brake_pwm.

        Output = slope feed-forward + learned correction + proportional term. The hold
        level is learned per unit of sin(slope), so the crest and the foot of the slope,
        where the car is only partly tilted, get proportionally less brake: at the crest
        the full hold level stopped the car dead on −6…−12° (run15, 56.8–57.8 s)."""
        brake = self.config.get("brake_pwm", 0)
        target, ahead = self._descent_target(), -self._slope_decel()/SLOPE_PWM_ACCEL
        pitch, offset = self._pitch, self._descent_offset()
        if offset is not None and offset >= 0 and (pitch is None or pitch > -CLIMB_TILT):
            pitch = -math.degrees(math.asin(SLOPE_SIN))  # the IMU missed the mapped slope (MAP_DESCENT_TILT)
        tilt = math.sin(math.radians(max(0., -(pitch or 0.))))
        unit = self._brake_hold if self._brake_hold is not None else BRAKE_HOLD*brake/SLOPE_SIN
        feed = unit*tilt
        if self._braking is None:
            self._braking, self._descent_time, self._descent_level = True, None, 0.
            self._brake_prev = None
        if self.wheel_speed is None:
            return round(feed)
        error = target-self.wheel_speed
        dt = 0. if self._descent_time is None else min(.1, now-self._descent_time)
        self._descent_time = now
        # BRAKE_LEAD: the proportional term acts on the speed BRAKE_LEAD ahead (the wheel speed is a 0.25 s average)
        prev, self._brake_prev = getattr(self, "_brake_prev", None), (now, self.wheel_speed)
        rate = 0.
        if prev is not None and now-prev[0] > .02:
            rate = max(-BRAKE_RATE_MAX, min(BRAKE_RATE_MAX, (self.wheel_speed-prev[1])/(now-prev[0])))
        lead_error = target-(self.wheel_speed+rate*BRAKE_LEAD)
        # Forward only when nearly stopped or nearly level (the foot of the slope): each
        # change of direction makes the firmware ramp to 0 first, which surges, and braked
        # to a stop the gearbox holds the car on the slope with PWM 0 (run12).
        stuck = self.wheel_speed < DESCENT_STUCK*target
        level = (pitch or 0.) > -self.config.get("slope_deg", 5)
        if self._brake_stuck and not stuck:
            self._descent_level = min(self._descent_level, 0.)  # rolling again: brake at once
        self._brake_stuck = stuck
        # well under the target near the foot (the target down at descent_speed): drive (BRAKE_RELEASE); not at
        # the crest, where gravity alone brings the speed up
        under = error > BRAKE_FORWARD_UNDER and target <= self.config.get("descent_speed", 0)+1
        top = base if stuck or level or under else 0
        raw = feed+ahead+self._descent_level+BRAKE_KP*lead_error
        if not ((raw >= top and error > 0) or (raw <= -brake and error < 0)):  # no windup at the limits (BRAKE_KI)
            self._descent_level = max(-brake-feed, min(top-feed, self._descent_level+BRAKE_KI*error*dt))
        if abs(error) < HOLD_BAND and not stuck and tilt > .5*SLOPE_SIN:
            self._brake_hold = min(0., .95*unit+.05*(feed+self._descent_level)/tilt)
        out = max(-brake, min(top, round(feed+ahead+self._descent_level+BRAKE_KP*lead_error)))
        if under and out < MAP_COAST:
            out = min(top, max(out, round(self._map_feed(target)) if self.lap_map is not None else base))
        if -14 < out < MAP_COAST and self._fw_pwm <= -14:
            out = MAP_COAST  # release the reverse fast (BRAKE_RELEASE)
        return out

    def _drive_pwm(self, vision, turn):
        pwm = self._choose_pwm(vision, turn)
        if self.active:
            r, imu = self.received or {}, getattr(self, "imu", None)
            yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
            self._run_log.append(dict(t=round(self.clock()-self._run_started_at, 2), pwm=pwm, turn=round(turn),
                                      speed=None if self.wheel_speed is None else round(self.wheel_speed),
                                      pitch=None if self._pitch is None else round(self._pitch, 1),
                                      slope=self._slope, lane=vision.get("state"),
                                      phase=self._ramp_phase, mode=self._development_control_mode,
                                      # mapping: raw wheel counters, yaw rate / heading, lane_cv crossing cues
                                      a=r.get("encoder_a"), b=r.get("encoder_b"),
                                      yr=None if yaw is None else round(yaw[0], 1),
                                      hd=None if yaw is None else round(yaw[1], 1),
                                      cr=bool(vision.get("crossing")), fo=vision.get("folds"),
                                      # correction steered on / centre-dash correction seen (DASH_FOLLOW)
                                      co=vision.get("correction"), dc=vision.get("dash_correction"),
                                      dn=vision.get("dash_near"),  # centre line off the car at the bottom row (%)
                                      th=None if self._dash_target is None else round(self._dash_target, 1),
                                      di=None if self._dash_time is None else round(self._dash_integral, 1),  # DASH_KI
                                      ft=self._foot,  # climb boost started by a stall at the ramp foot
                                      # IMU readings since the previous entry (imu.take_stats)
                                      im=imu.take_stats() if imu and hasattr(imu, "take_stats") else None,
                                      pr=None if self._pitch_raw is None else round(self._pitch_raw, 1),
                                      tr=round(self._trim, 1),
                                      ye=None if self._yaw_expected is None else round(self._yaw_expected, 1),
                                      ff=round(self._curve_ff_turn, 1),  # CURVE_FF
                                      lt=None if self._lean_term is None else round(self._lean_term, 1),  # LEAN_SPEED
                                      lp=None if self._lap_pos is None else round(self._lap_pos),
                                      sp=(None if getattr(self, "_sprint", None) is None  # SPRINT
                                          else "brake" if self._sprint["brake"] else "run"),
                                      vt=None if self._map_target is None else round(self._map_target),
                                      vp=None if self._map_target is None or self._map_predicted is None
                                      else round(self._map_predicted)))  # MAP_LEAD
        return pwm

    def _sprint_pwm(self):
        """SPRINT: full PWM from the start to SPRINT_PAST ticks past the first sensor pass, then reverse braking to a
        stop; None when not sprinting."""
        s, r = getattr(self, "_sprint", None), self.received
        if s is None or not r:
            return None
        if s["brake"]:
            if self.wheel_speed is not None and self.wheel_speed <= SPRINT_STOP_SPEED:
                self._sprint, self._sprint_halt = None, True  # step() stops the run
                return 0
            return -SPRINT_BRAKE_PWM
        here = (r["encoder_a"], r["encoder_b"])
        if s["start"] is None:
            s["start"] = here
        if s["gate"] is None and self._lap_marks:
            s["gate"] = here  # the timing sensor has just been passed
        ref, limit = (s["gate"], SPRINT_PAST) if s["gate"] is not None else (s["start"], SPRINT_MAX)
        travelled = (abs(_delta(here[0], ref[0]))+abs(_delta(here[1], ref[1])))/2
        if travelled >= limit:
            s["brake"] = True
            self.message = ("直線衝刺：已通過起點感應器，煞車停車中。" if s["gate"] is not None
                            else "直線衝刺：未看到起點感應器，已達最長距離，煞車停車中。")
            return -SPRINT_BRAKE_PWM
        return SPRINT_PWM

    def _choose_pwm(self, vision, turn):
        base = round(self.config["pwm"])
        target = self.config.get("climb_speed", 0)
        ceiling = max(base, round(self.config.get("climb_pwm", base)))
        now = self.clock()
        slope = self._update_slope()
        self._track_lap(vision, slope)
        sprint = self._sprint_pwm()
        if sprint is not None:
            return sprint
        if getattr(self, "_launching", False):  # LAUNCH
            if (now-self._run_started_at >= CLIMB_DELAY
                    or (self.wheel_speed is not None and self.wheel_speed >= LAUNCH_CAP)):
                self._launching = False
            else:
                return LAUNCH_PWM
        if ((slope == "down" or self._map_descent()) and not self._at_bend()
                and self.config.get("descent_speed") and self.config.get("brake_pwm")):
            self._climb, self._climb_time = 0., None
            self._descent = None  # the slow zone leads to this slope and ends here
            return self._brake_pwm(base, now)
        if self._braking:
            # leaving the slope: continue from coasting, not from reverse
            self._braking, self._descent_level, self._descent_time = None, max(0., self._descent_level), None
        # the slow zone must never hold the car back on a climb, and with a lap position the lap map sets the speed to
        # the crest (lap_map CREST_SPEED; 2026-11-05 the zone held PWM ≤ 95 from 14.5k: 3896 → 3000 at the crest)
        on_map = self.config.get("map_speed") and self._lap_pos is not None
        descent = self._descent_pwm(base, now) if slope != "up" and not on_map else None
        if descent is not None:
            self._climb, self._climb_time = 0., None
            return descent
        self._ramp_foot()
        mapped = self._map_pwm(slope, now, turn)
        if mapped is not None:
            self._climb, self._climb_time = 0., None
            return mapped
        uphill = slope_floor = self._uphill_floor(base)
        if uphill and self.wheel_speed is not None and self.wheel_speed > (target or 2000):
            uphill = 0  # faster than a climb allows: not actually going up (run12: 5000 tick/s)
        # A tight turn slows the wheels too; that is not a ramp to boost on. With the IMU
        # the climb boost needs the nose up a little: on the flat after the slow zone it
        # pushed the car to 1840 tick/s at the crest of the downhill (run14, 21–22 s), but
        # requiring the full uphill state left the car stalled at the foot of the ramp,
        # front wheels on it at only 4–6° (run15, 23.8–27.5 s).
        if (not target or self.wheel_speed is None or now-self._run_started_at < CLIMB_DELAY
                or self._ramp_phase == "turn" or (self._pitch is not None and self._pitch < CLIMB_TILT and not self._foot)):
            self._climb, self._climb_time = 0., None
            if self._ramp_phase == "turn" and self.lap_map is not None and self.config.get("map_speed"):
                # SHORTCUT_HOLD: keep the approach speed through the full-lock turn (was base, 95)
                scrub = MAP_STEER_DRAG*max(0., abs(self.config["shortcut_turn"])-MAP_STEER_FROM)
                return max(base, min(255, round(self._map_feed(JUNCTION_SPEED)+scrub)))
            return max(base, uphill)
        error = target-self.wheel_speed
        dt = 0. if self._climb_time is None else min(.1, now-self._climb_time)
        self._climb_time = now
        if self._foot:
            ceiling = min(ceiling, FOOT_PWM)
        rate = CLIMB_KI*(CLIMB_RELEASE if error < 0 else CLIMB_STALL if self.wheel_speed < .3*target else 1.)
        self._climb = max(0., min(ceiling-base, self._climb+rate*error*dt))
        # CLIMB_OPEN: no lip limits once the nose is up on the ramp. Until 2026-11-05 also only after the lip hold had
        # lined the car up: that run the hold steered up to +100 on the ramp and the boost stayed at the lip cap (205)
        # longer, 2333 tick/s a quarter up the ramp against 2646 (+0.25 s); the hold's steering (≤ 100, damped) is
        # not the full-lock vision that made the lip cap necessary.
        on_ramp = not self._foot and self._pitch is not None and self._pitch >= CLIMB_OPEN
        if on_ramp:
            pass
        elif error < 0:
            # Over the target the boost built up against a stall is not needed: back to the
            # slope floor at once instead of bleeding it off (run16: broke free from the
            # foot at PWM 206 and shot to 2341 tick/s on the ramp).
            self._climb = min(self._climb, max(0., slope_floor-base))
        elif self.wheel_speed > CLIMB_FREE_SPEED*target:
            self._climb = min(self._climb, max(0., slope_floor+CLIMB_FREE-base))  # rolling again (CLIMB_FREE)
        return max(base, uphill, min(ceiling, round(base+CLIMB_KP*error+self._climb)))

    def _track_lap(self, vision, slope):
        """Advance the lap position; landmarks are the starts of these states."""
        tracker, r = self.lap_map, self.received
        if tracker is None or not r:
            self._lap_pos = None
            return
        phase, was_slope, was_cross, was_hold = self._map_prev
        crossing = bool(vision.get("crossing"))
        # The speed cap is for driving blind through a figure-8 crossing. lane_cv's hold elsewhere is
        # replaced by line following or the shortcut lane's gyro steering, so only the hold the car
        # really drives counts (2026-11-03, 94.5 s: the platform's dashes started one after the
        # shortcut turn and held the straight lane at 1756 tick/s from 2.6k to 11.6k).
        holding = vision.get("geometry_state") in ("crossing", "island")
        events = [name for name, now, before in (("shortcut", self._ramp_phase == "turn", phase == "turn"),
                                                  ("descent", slope == "down", was_slope == "down"),
                                                  ("climb", slope == "up", was_slope == "up"),
                                                  ("crest", self._ramp_phase == "top" and phase == "climb", False),
                                                  ("crossing", crossing, was_cross)) if now and not before]
        sensor, self._sensor_event = self._sensor_event, None
        if sensor is not None:
            events.append("sensor")
        self._map_prev = (self._ramp_phase, slope, crossing, holding)
        if holding and not was_hold:
            if self._hold_speed is None:
                self._hold_speed = self.wheel_speed
            self._hold_end = None
        elif not holding and was_hold:
            self._hold_end = (r["encoder_a"], r["encoder_b"])
        if not holding and self._hold_end is not None:
            after = (abs(_delta(r["encoder_a"], self._hold_end[0]))+abs(_delta(r["encoder_b"], self._hold_end[1])))/2
            if after > POST_HOLD:
                self._hold_speed = self._hold_end = None
        pos = tracker.update((r["encoder_a"], r["encoder_b"]), events)
        if sensor is not None and tracker.synced == "sensor" and not tracker.since and pos is not None and self.wheel_speed:
            # the landmark is where the frame was taken; the car has moved on since
            pos = tracker.pos = (pos+self.wheel_speed*max(0., min(.3, self.clock()-sensor))) % tracker.lap
        self._lap_pos = pos if tracker.confirmed else None
        self._heading_sync()
        self._track_heading()

    def _heading_sync(self):
        """HEADING_SYNC: re-sync the lap position where the gyro shows the car turning into a mapped corner."""
        tracker, imu = self.lap_map, getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        if tracker is None or yaw is None or self._lap_pos is None:
            return
        lap, pos, state = tracker.lap, self._lap_pos, self._sync_state
        inside = lambda lo, hi: (pos-lo) % lap <= (hi-lo) % lap
        for item in tracker.data.get("heading_syncs", []):
            if item.get("unsynced_only") and tracker.synced is not None:
                continue  # HEADING_SYNC_T01: only until the first landmark or sync of the run
            s = state.setdefault(item["name"], dict(sum=0., n=0, done=False))
            if inside(*item["ref"]):
                if s["done"]:
                    s.update(sum=0., n=0, done=False)  # a new lap
                s["sum"], s["n"] = s["sum"]+yaw[1], s["n"]+1
            elif not s["done"] and s["n"] >= HEADING_SYNC_SAMPLES and inside(*item["window"]):
                turned = (yaw[1]-s["sum"]/s["n"])*(1 if item.get("right", True) else -1)
                if turned >= item["deg"]:
                    s["done"] = True
                    off = abs(((pos-item["at"]+lap/2) % lap)-lap/2)
                    if off <= item.get("tolerance", HEADING_SYNC_TOLERANCE):
                        tracker.pos, tracker.since, tracker.synced = float(item["at"]), 0., item["name"]
                        self._lap_pos = tracker.pos
                        self._sync_log.append((round(self.clock()-self._run_started_at, 2), item["name"], round(pos)))

    def _map_pwm(self, slope, now, turn=0.):
        """PWM towards the lap map's target speed, or None where the map does not apply."""
        straight = self.config.get("map_speed", 0)
        # Nose up at the foot of the ramp (pitch 4.9-5.2° before the 'up' state, 2026-11-02 two-lap
        # log) the climb boost has to build: in 'ramp' shortcut mode it marks the climb.
        if (not straight or self._lap_pos is None or (slope is not None and not self._at_bend() and not (CREST_HANDOVER and self._at_crest(slope)))
                or self._ramp_phase == "turn"
                or (self._pitch is not None and self._pitch >= CLIMB_TILT) or self._foot
                or self.wheel_speed is None or now-self._run_started_at < CLIMB_DELAY):
            self._map_target, self._map_time = None, None
            return None
        target = self._map_target_at(self._lap_pos, straight)
        if self._map_time is None:  # entering map control: start from the PWM that got us here
            self._map_level, self._map_saved = 0., None
        error = target-self.wheel_speed
        dt = 0. if self._map_time is None else min(.1, now-self._map_time)
        # braking for a corner: the level from before it comes back on the corner's target (MAP_KP_OVER comment)
        falling = self._map_target is not None and target < self._map_target-1
        rising = self._map_target is not None and target > self._map_target+1
        if self._map_saved is not None and (error >= 0 or rising):
            self._map_level, self._map_saved = max(self._map_level, self._map_saved), None
        elif self._map_saved is None and falling and error < 0:
            self._map_saved = self._map_level
        self._map_target, self._map_time = target, now
        scrub = MAP_STEER_DRAG*max(0., abs(turn-self._trim)-MAP_STEER_FROM)*max(0., min(1., 1+error/MAP_STEER_OVER))
        feed = self._map_feed(target)+scrub  # full-lock scrub, not while braking (MAP_STEER_OVER)
        # MAP_LEAD: the proportional and braking terms act on the speed predicted MAP_LEAD ahead against the target
        # where the car will be then; the integral keeps learning from the measured error
        self._map_predicted = self._predict_speed(MAP_LEAD) if MAP_LEAD else None
        lead_error = error
        if self._map_predicted is not None:
            later = self._map_target_at(self._lap_pos+self.wheel_speed*MAP_LEAD, straight)
            lead_error = later-self._map_predicted
        floor = MAP_COAST if lead_error < -MAP_BRAKE_OVER else 0  # no reversing for corners (MAP_COAST)
        proportional = MAP_KP*lead_error+(MAP_KP_OVER-MAP_KP)*min(0., lead_error+MAP_BRAKE_OVER)
        raw = feed+proportional+self._map_level
        if not ((raw >= 255 and error > 0) or (raw <= floor and error < 0)):  # no windup at the PWM limits (MAP_TABLE)
            clamped = max(-MAP_BAND, min(MAP_BAND, error))
            self._map_level = max(-MAP_TRIM, min(MAP_TRIM, self._map_level+MAP_KI*clamped*dt))
        out = max(floor, min(255, feed+proportional+self._map_level))
        share = max(0., min(1., (-lead_error-MAP_BRAKE_OVER)/MAP_BRAKE_SPAN))  # braking (MAP_BRAKE_SPAN, MAP_COAST)
        out = round(out+(MAP_COAST-out)*share) if out > MAP_COAST else round(out)
        if self._fw_time is not None and self._fw_pwm >= 0:  # MAP_SLEW
            self._firmware_step(self.clock())
            out = round(max(self._fw_pwm-MAP_SLEW, min(self._fw_pwm+MAP_SLEW, out)))
        if out < MAP_COAST and self._fw_pwm <= -14:
            out = MAP_COAST  # still reversing from the downhill's brake: release it fast (BRAKE_RELEASE)
        return out

    def _at_crest(self, slope):
        """CREST_HANDOVER: the 'up' state still on at the platform's top (pitch back under CLIMB_TILT, CREST_AFTER ticks
        or more past the mapped climb): the lap map sets the speed there instead of the base PWM."""
        if slope != "up" or self._pitch is None or self._pitch >= CLIMB_TILT or self._lap_pos is None or self.lap_map is None:
            return False
        lap = self.lap_map.lap
        return any(CREST_AFTER <= (self._lap_pos-c) % lap <= CREST_AFTER+CREST_SPAN
                   for c in self.lap_map.data["landmarks"].get("climb", []))

    def _map_target_at(self, pos, straight):
        """Lap-map target at pos, with the start's slack (START_SLACK) and the blind-hold cap."""
        tracker, lap = self.lap_map, self.lap_map.lap
        args = (straight, self.config.get("map_corner", 1.), self.config.get("map_decel", 2000),
                self.config.get("descent_speed", 0), JUNCTION_SPEED)
        target = tracker.target(pos % lap, *args)
        if tracker.synced is None:  # still on the assumed start position
            target = min(target, tracker.target((pos+START_SLACK) % lap, *args))
        for item in tracker.data.get("heading_syncs", []):  # HEADING_SYNC: brake as if that far on before the sync
            lo, hi = item["ref"][0], item["at"]
            if item.get("slack") and (pos-lo) % lap <= (hi-lo) % lap and tracker.synced != item["name"]:
                target = min(target, tracker.target((pos+item["slack"]) % lap, *args))
        if self._hold_speed is not None:
            target = min(target, max(self._hold_speed, 1000.))  # no speeding up while driving blind
        soft, r = getattr(self, "_resume_at", None), self.received
        if soft is not None and r:  # RESUME_SOFT
            travelled = (abs(_delta(r["encoder_a"], soft[0]))+abs(_delta(r["encoder_b"], soft[1])))/2
            if travelled >= RESUME_SOFT[1]:
                self._resume_at = None
            else:
                if target > RESUME_SOFT[0]:
                    target = RESUME_SOFT[0]+(target-RESUME_SOFT[0])*travelled/RESUME_SOFT[1]
        return target

    def _firmware_step(self, now):
        """Advance the estimate of the PWM the firmware is really driving (MAP_LEAD) to now."""
        if self._fw_time is not None:
            self._fw_pwm = _firmware_ramp(self._fw_pwm, self._fw_cmd, max(0., now-self._fw_time))
        self._fw_time = now

    def _predict_speed(self, lead):
        """Wheel speed `lead` s ahead with the firmware's present PWM held, a first-order car (MAP_LEAD)."""
        if self.wheel_speed is None or self._fw_time is None:
            return None
        self._firmware_step(self.clock())
        speed, pwm, step, t = float(self.wheel_speed), self._fw_pwm, .02, 0.
        steady = self._map_steady(pwm)
        tau = MAP_TAU_DOWN if steady < speed and speed >= MAP_TAU_DOWN_FROM else MAP_TAU  # MAP_TAU_DOWN
        while t < lead-1e-9:
            speed += (steady-speed)/tau*step
            t += step
        return speed

    def _map_steady(self, pwm):
        """Steady wheel speed on the flat for a firmware PWM: pwm_table read backwards (0 at or below its first PWM)."""
        points = sorted(self.lap_map.data.get("pwm_table") or [])
        if not points:
            data = self.lap_map.data
            return max(0., (pwm-data.get("pwm_offset", 0.))/data["pwm_per_speed"])
        if pwm <= points[0][1]:
            return 0.
        for (v0, p0), (v1, p1) in zip(points, points[1:]):
            if pwm <= p1:
                return v0+(v1-v0)*(pwm-p0)/(p1-p0)
        return float(points[-1][0])

    def _map_feed(self, speed):
        """Feed-forward PWM for a steady wheel speed on the flat: lap-map.json pwm_table (MAP_TABLE), else the affine fit."""
        data = self.lap_map.data
        table = data.get("pwm_table")
        if not table:
            return data.get("pwm_offset", 0.)+data["pwm_per_speed"]*speed
        points = sorted(table)
        if speed <= points[0][0]:
            return points[0][1]
        for (v0, p0), (v1, p1) in zip(points, points[1:]):
            if speed <= v1:
                return p0+(p1-p0)*(speed-v0)/(v1-v0)
        return points[-1][1]

    def _descent_target(self):
        """Wheel speed on the downhill: with a lap position falling from the crest's speed to descent_speed before
        the bend at its foot (lap_map CREST_SPEED), else descent_speed (BEND_AT comment)."""
        offset, speed = self._descent_offset(), self.config["descent_speed"]
        if offset is None or not hasattr(self.lap_map, "slope_speed"):
            return speed
        return self.lap_map.slope_speed(offset, speed)

    def _slope_decel(self):
        """Deceleration of _descent_target where it falls (tick/s²), else 0."""
        offset = self._descent_offset()
        if offset is None or not hasattr(self.lap_map, "slope_decel"):
            return 0.
        return self.lap_map.slope_decel(offset, self.config["descent_speed"])

    def _at_bend(self):
        """At the bend at the downhill's foot by the lap map (BEND_HANDOVER before it to its end)."""
        if self._lap_pos is None or self.lap_map is None:
            return False
        lap = self.lap_map.lap
        return any(BEND_AT-BEND_HANDOVER <= ((self._lap_pos-p+lap/2) % lap)-lap/2 <= BEND_AT+BEND_LENGTH
                   for p in self.lap_map.data["landmarks"].get("descent", []))

    def _descent_offset(self):
        """Ticks past the mapped descent inside MAP_DESCENT, or None (outside it, or without a lap position)."""
        if self._lap_pos is None or self.lap_map is None:
            return None
        lap = self.lap_map.lap
        for p in self.lap_map.data["landmarks"].get("descent", []):
            offset = ((self._lap_pos-p+lap/2) % lap)-lap/2
            if -MAP_DESCENT[0] <= offset <= MAP_DESCENT[1]:
                return offset
        return None

    def _map_descent(self):
        """Inside the mapped downhill (MAP_DESCENT), whatever the pitch reads; False without a lap position."""
        return self._descent_offset() is not None

    def _ramp_foot(self):
        """Update and return the FOOT_ZONE stall flag (needs a lap position and the wheel speed)."""
        tracker, speed = self.lap_map, self.wheel_speed
        if self._lap_pos is None or tracker is None or speed is None:
            self._foot = False
            return False
        lap = tracker.lap
        near = any(FOOT_ZONE[0] <= ((self._lap_pos-p+lap/2) % lap)-lap/2 <= FOOT_ZONE[1]
                   for p in tracker.data["landmarks"].get("climb", []))
        if not near:
            self._ramp_done = False
        stall = near and speed <= FOOT_RELEASE and speed < FOOT_SPEED
        lip = near and self._pitch is not None and self._pitch >= CLIMB_TILT  # nose up at the lip (RAMP_TURN_LIP)
        if (stall and not self._foot or lip) and not self._ramp_done:
            imu, r = getattr(self, "imu", None), self.received
            yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
            if yaw is not None and r:
                turn = RAMP_TURN if stall else self._ramp_lip_turn(yaw[1])
                self._ramp_hold = dict(heading=yaw[1]+turn, at=(r["encoder_a"], r["encoder_b"]))
                self._ramp_done = True
        if not near or speed > FOOT_RELEASE:
            self._foot = False
        elif speed < FOOT_SPEED:
            self._foot = True
        return self._foot

    def _ramp_lip_turn(self, heading):
        """RAMP_MAP: degrees from this heading to the ramp's, from the lap map; RAMP_TURN_LIP without enough samples."""
        tracker, ref = self.lap_map, self._ramp_ref
        mapped = tracker.heading(RAMP_MAP_AT) if tracker is not None else None
        if mapped is None or len(ref) < RAMP_MAP_MIN:
            return RAMP_TURN_LIP
        offset = sorted(ref)[len(ref)//2]
        return max(RAMP_MAP_TURN[0], min(RAMP_MAP_TURN[1], mapped+offset+RAMP_MAP_BIAS-heading))

    def _ramp_steer(self):
        """Gyro steering from the stall at the ramp's lip onto the ramp's heading (RAMP_TURN), or None."""
        hold, r = self._ramp_hold, self.received
        imu = getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        if hold is None or yaw is None or not r:
            self._ramp_hold = None
            return None
        travelled = (abs(_delta(r["encoder_a"], hold["at"][0]))+abs(_delta(r["encoder_b"], hold["at"][1])))/2
        seen = (self._last_vision or {}).get("preview_correction")
        seen = seen if type(seen) in (int, float) else None
        lined = abs(hold["heading"]-yaw[1]) < RAMP_LINED[0] and abs(yaw[0]) < RAMP_LINED[1]
        hold["biased"] = hold.get("biased") or lined  # lined up once: lean towards the lane (RAMP_BIAS)
        bias = 0.
        if hold["biased"] and seen is not None:
            bias = max(-RAMP_BIAS_MAX, min(RAMP_BIAS_MAX, RAMP_BIAS*seen))*max(0., 1-abs(yaw[0])/DASH_BIAS_YAW)
        # Vision takes over only once it sees the lane near the middle. Until 2026-11-05 no lines (seen None) counted
        # too: 105452Z leaned 12° right, the lines left the view, the hold ended and the last command (86) was held
        # 0.9 s up the ramp; the car turned right, the pitch stayed under CLIMB_OPEN (PWM 181-241) and the climb fell
        # to 2180 tick/s (T09→T10 +0.72 s). Without lines the hold now carries on to the ramp's heading (no lean).
        edge = (seen is not None and abs(seen) >= RAMP_EDGE and travelled > RAMP_EDGE_AFTER
                and abs(yaw[0]) < RAMP_EDGE_YAW)  # RAMP_EDGE: the car is at a line, vision steers it back
        if (travelled > (RAMP_HOLD_BIASED if hold["biased"] else RAMP_HOLD) or edge
                or (lined and seen is not None and abs(seen) < RAMP_VISION)):
            self._ramp_hold = None
            return None
        target = hold["heading"]+bias
        self._dash_target = target  # logged as th
        return max(-DASH_STEER_LIMIT, min(DASH_STEER_LIMIT, self._trim+RAMP_GAIN*(target-yaw[1])-RAMP_DAMP*yaw[0]))

    def _lean_speed(self, value, vision):
        """LEAN_SPEED: the correction with its lean term at LEAN_SHARE × speed / steer_ref (at least LEAN_SHARE)."""
        self._lean_term = None
        lean = vision.get("heading_deg")
        gain = (vision.get("detector_config") or {}).get("heading_gain")
        if (not LEAN_SHARE or type(lean) not in (int, float) or type(gain) not in (int, float) or abs(value) >= 99.5
                or vision.get("geometry_state") not in ("both", "tracked") or self.wheel_speed is None):
            return value
        term = max(-LEAN_LIMIT, min(LEAN_LIMIT, gain*lean))
        ref = self.config.get("steer_ref", 0) or 0
        self._lean_term = term*LEAN_SHARE*(max(1., self.wheel_speed/ref) if ref else 1.)
        return max(-100., min(100., value-term+self._lean_term))

    def _yaw_damp(self, error=0.):
        """Turn units to take off the vision steering (logical, right positive): the gyro damping, less the
        mapped curvature's share of the steering (CURVE_FF), which the vision then does not have to make up."""
        self._curve_ff_turn = self._curve_ff(error)
        return self._gyro_damp(error)-self._curve_ff_turn

    def _curve_ff(self, error=0.):
        """Turn units (logical, right positive) for CURVE_FF_SHARE of the mapped curvature ahead, faded out as the
        vision correction (error, %) points the other way (CURVE_FF_YIELD); 0 without a lap position and from the
        climb landmark to the end of MAP_DESCENT."""
        tracker, pos, speed = self.lap_map, self._lap_pos, self.wheel_speed
        if (not CURVE_FF_SHARE or tracker is None or pos is None or speed is None or self._ramp_phase is not None
                or (not START_UNSYNCED_STEER and tracker.synced is None)
                or self._slope is not None or self._development_control_mode == "dash" or self._map_descent()):
            return 0.
        lap, marks = tracker.lap, tracker.data["landmarks"]
        for climb in marks.get("climb", []):
            for down in marks.get("descent", []):
                if (pos-climb) % lap <= (down-climb) % lap+MAP_DESCENT[1]:
                    return 0.
        corners = tracker.data.get("corners", [])
        here = next((c for c in corners if (pos-c["from"]) % lap <= (c["to"]-c["from"]) % lap), None)
        plain = self._offset_read(pos) == pos and self._map_offset(pos) != 0  # the offset would reach T09
        ahead = (pos if plain else pos+self._map_offset(pos))+speed*CURVE_FF_LEAD  # MAP_OFFSET
        curvature = self._map_curvature(ahead)
        if curvature is None:
            return 0.
        scale = 1. if here is None or plain else here.get("ff", 1.)  # plain: the feed as before CURVE_FF_BOOST
        boost = here  # the corner whose "ff" / "ff_limit" apply
        if scale > 1 and not (ahead-here["from"]) % lap <= (here["to"]-here["from"]) % lap:
            # CURVE_FF_BOOST: a corner's ff > 1 never reaches into a corner without one (T08 → T09 as before). Into
            # one that has its own (T06 → T07 → T08, all right-handers) that corner's applies (CURVE_FF_CHAIN: the
            # plain share there dropped the feed 46 → 18 → 36 and 70 → 13 → 40 between them, the wheel unwinding
            # and winding again).
            boost = next((c for c in corners if (ahead-c["from"]) % lap <= (c["to"]-c["from"]) % lap), None)
            scale = boost.get("ff", 1.) if boost is not None and boost.get("ff", 1.) > 1 else 1.
        share = CURVE_FF_SHARE*scale
        cap = boost.get("ff_limit", CURVE_FF_LIMIT) if scale > 1 else CURVE_FF_LIMIT  # CURVE_FF_FULL
        ff = max(-cap, min(cap, share*curvature/CURVE_FF_PER_UNIT))
        # the vision sees the car on the corner's inside already: the vision decides (CURVE_FF_YIELD; a boosted
        # corner's own "ff_yield", CURVE_FF_SOFT)
        give = boost.get("ff_yield", CURVE_FF_YIELD) if scale > 1 else CURVE_FF_YIELD
        arc, weight = self._arc(pos)  # CURVE_ARC
        if arc is not None:
            ff = weight*arc.get("feed", 1.)*self._arc_turn(arc, pos, lap)+(1-weight)*ff  # ARC_PURSUIT: "feed"
            give = weight*arc.get("yield", give)+(1-weight)*give
        return ff*max(0., min(1., 1+math.copysign(1., ff)*error/give)) if ff else 0.

    @staticmethod
    def _arc_turn(arc, pos, lap):
        """CURVE_ARC: the arc's turn at pos; a "profile" [[pos, turn], …] is interpolated (CURVE_ARC_PROFILE)."""
        points = arc.get("profile")
        if not points:
            return arc["turn"]
        past = (pos-arc["from"]) % lap
        xs = [((p-arc["from"]) % lap, t) for p, t in points]
        if past <= xs[0][0]:
            return xs[0][1]
        for (x0, t0), (x1, t1) in zip(xs, xs[1:]):
            if past <= x1:
                return t0+(t1-t0)*(past-x0)/max(1., x1-x0)
        return xs[-1][1]

    def _arc(self, pos):
        """CURVE_ARC: (zone, weight 0…1) for the lap-map arc around pos, else (None, 0)."""
        tracker = self.lap_map
        if tracker is None or pos is None:
            return None, 0.
        lap = tracker.lap
        for z in tracker.data.get("arcs", []):
            span, past = (z["to"]-z["from"]) % lap, (pos-z["from"]) % lap
            if past <= span:
                ramp = max(1., z.get("ramp", 1000))
                return z, max(0., min(1., past/ramp, (span-past)/ramp))
        return None, 0.

    def _offset_read(self, pos):
        """pos + MAP_OFFSET, but where the offset would carry the read into a corner without feed ("ff": 0, T09) the
        map is read at pos itself, as without the offset (so T08's offset leaves the approach to T09 as before)."""
        tracker = self.lap_map
        read = pos+self._map_offset(pos)
        if tracker is None or read == pos:
            return read
        lap, corners = tracker.lap, tracker.data.get("corners", [])
        here = next((c for c in corners if (pos-c["from"]) % lap <= (c["to"]-c["from"]) % lap), None)
        nxt = next((c for c in corners if (read-c["from"]) % lap <= (c["to"]-c["from"]) % lap), None)
        if nxt is not None and nxt is not here and nxt.get("ff", 1.) == 0:
            return pos
        return read

    def _map_offset(self, pos):
        """MAP_OFFSET: ticks to add to pos inside (and that far before) a lap-map corner with an "offset"."""
        tracker = self.lap_map
        if tracker is None or pos is None:
            return 0.
        lap = tracker.lap
        return next((c["offset"] for c in tracker.data.get("corners", [])
                     if c.get("offset") and (pos-c["from"]+c["offset"]) % lap <= (c["to"]-c["from"]) % lap+c["offset"]), 0.)

    def _map_curvature(self, pos):
        """Mapped road curvature at pos (degrees per tick, right positive), between bin centres; None without one."""
        tracker = self.lap_map
        if tracker is None:
            return None
        size = tracker.data["bin"]
        at = pos/size-.5
        k = math.floor(at)
        a, b = tracker.yaw_rate(k*size, 1.), tracker.yaw_rate((k+1)*size, 1.)
        return None if a is None or b is None else a+(at-k)*(b-a)

    def _corner_ahead(self):
        """A mapped corner (CROSSING_CORNER) within CROSSING_CORNER_AHEAD ahead of the lap position."""
        if self._lap_pos is None or self.lap_map is None:
            return False
        for ahead in range(0, CROSSING_CORNER_AHEAD+1, 250):
            curvature = self._map_curvature(self._lap_pos+ahead)
            if curvature is not None and abs(curvature) >= CROSSING_CORNER:
                return True
        return False

    def _gyro_damp(self, error=0.):
        """Turn units to take off the vision steering against unwanted yaw (logical, right positive)."""
        imu, tracker = getattr(self, "imu", None), self.lap_map
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        if yaw is None or tracker is None or self._lap_pos is None or self.wheel_speed is None:
            return 0.
        if not START_UNSYNCED_STEER and tracker.synced is None:
            return 0.  # START_UNSYNCED_STEER: the position is only the assumed start
        # the dashed centre line is straight (DASH_FOLLOW)
        expected = (0. if self._development_control_mode == "dash"
                    else tracker.yaw_rate(self._offset_read(self._lap_pos), self.wheel_speed))  # MAP_OFFSET
        arc, weight = self._arc(self._lap_pos)  # CURVE_ARC: the arc's own rate, not the weave learnt into the map
        if arc is not None and expected is not None and self._development_control_mode != "dash":
            turn = self._arc_turn(arc, self._lap_pos, tracker.lap)
            expected = weight*turn*arc["per_unit"]*self.wheel_speed+(1-weight)*expected
        if expected is None:
            return 0.
        self._yaw_expected = expected
        excess = yaw[0]-expected
        if abs(expected) >= CORNER_YAW:  # a mapped corner: only what is beyond CORNER_YAW_BAND of the smoothed map
            excess = math.copysign(max(0., abs(excess)-CORNER_YAW_BAND), excess)
        damp = max(-YAW_DAMP_LIMIT, min(YAW_DAMP_LIMIT, YAW_DAMP*excess))
        if damp*error > 0:  # it would take steering away from the way out of the corner's outer line (CORNER_RECOVER)
            damp *= 1-self._corner_recover(error)
        return damp

    def _corner_recover(self, error):
        """0…1: how far the vision correction (%) is towards the inside of a mapped corner (CORNER_RECOVER, or the
        corner's own lap-map "recover" band)."""
        if self._lap_pos is None or self.lap_map is None or not self.wheel_speed:
            return 0.
        band, lap = CORNER_RECOVER, self.lap_map.lap
        for c in self.lap_map.data.get("corners", []):
            if c.get("recover") and (self._lap_pos-c["from"]) % lap <= (c["to"]-c["from"]) % lap:
                band = c["recover"]
        if not band:
            return 0.
        expected = self.lap_map.yaw_rate(self._lap_pos, self.wheel_speed)
        if expected is None or abs(expected) < CORNER_YAW or (error > 0) != (expected > 0):
            return 0.
        lo, hi = band
        return max(0., min(1., (abs(error)-lo)/(hi-lo)))

    def _steer_trim(self):
        """Learned servo trim, added to the vision steering (TRIM_INIT …): with it the lane centre sits
        on camera_center instead of where the P term balances the servo offset."""
        return self._trim

    def _shape_turn(self, turn):
        """Just before the mapped shortcut turn the vision may not steer right of straight (SHORTCUT_PRE)."""
        if (self.config.get("shortcut") != "ramp" or self._ramp_phase != "top" or self._lap_pos is None
                or self.lap_map is None):
            return turn
        lap = self.lap_map.lap
        if not any(-SHORTCUT_PRE[0] <= ((self._lap_pos-p+lap/2) % lap)-lap/2 <= SHORTCUT_PRE[1]
                   for p in self.lap_map.data["landmarks"].get("shortcut", [])):
            return turn
        return max(turn, self._trim) if self.config.get("invert_steering") else min(turn, self._trim)

    def _steer_scale(self, error=0.):
        ref, v = self.config.get("steer_ref", 0), self.wheel_speed
        arc, weight = self._arc(self._lap_pos)  # CURVE_ARC_VISION: the feed turns, the vision only trims
        trim = 1-weight*(1-arc.get("vision", 1.)) if arc is not None else 1.
        if not ref or v is None or v <= ref:
            return trim
        return trim*(ref/v+(1-ref/v)*self._corner_recover(error))  # full gain on the way back from a corner's outer line

    def _damping_scale(self):
        """ARC_DAMPING: the arc's "damping" weights the vision's derivative term inside it (faded with its weight)."""
        arc, weight = self._arc(self._lap_pos)
        return 1+weight*(arc.get("damping", 1.)-1) if arc is not None else 1.

    def _uphill_floor(self, base):
        """Minimum PWM on an incline: uphill_pwm on the full ramp, scaled down from there
        to the set PWM at CLIMB_TILT, so the foot of the ramp already gets part of it."""
        floor, pitch = self.config.get("uphill_pwm", 0), self._pitch
        if not floor or pitch is None or pitch < CLIMB_TILT:
            return 0
        share = min(1., (pitch-CLIMB_TILT)/(UP_FULL-CLIMB_TILT))
        return round(base+(floor-base)*share)

    def _tunnel2_bias(self):
        """TUNNEL2_LEFT: correction (%) added to the line following before the tunnel-2 pillar, else 0."""
        if self._lap_pos is None or self.lap_map is None:
            return 0.
        index, lo, hi = TUNNEL2_LEFT
        crossings = sorted(self.lap_map.data["landmarks"].get("crossing", []))
        if len(crossings) <= index:
            return 0.
        past = (self._lap_pos-crossings[index]) % self.lap_map.lap
        if not lo <= past <= hi:
            return 0.
        return TUNNEL2_LEFT_BIAS*min(1., (past-lo)/TUNNEL2_LEFT_RAMP, (hi-past)/TUNNEL2_LEFT_RAMP)

    def _side_recheck_zone(self):
        """SIDE_RECHECK_ZONE: crossing 2 → past tunnel 2 (lane_cv may overrule a remembered line side only here)."""
        if self._lap_pos is None or self.lap_map is None:
            return False
        index, lo, hi = SIDE_RECHECK_ZONE
        crossings = sorted(self.lap_map.data["landmarks"].get("crossing", []))
        if len(crossings) <= index:
            return False
        return lo <= (self._lap_pos-crossings[index]) % self.lap_map.lap <= hi

    def _island_forced_side(self):
        """ISLAND_RIGHT / ISLAND_LEFT: the side this crossing's island V is passed on, by lap position (else None)."""
        if self._lap_pos is None or self.lap_map is None:
            return None
        crossings = sorted(self.lap_map.data["landmarks"].get("crossing", []))
        lap = self.lap_map.lap
        for side, (index, lo, hi) in (("right", ISLAND_RIGHT), ("left", ISLAND_LEFT)):
            if len(crossings) > index and lo <= (self._lap_pos-crossings[index]) % lap <= hi:
                return side
        return None

    def _straight_hold(self, vision):
        return self.config.get("encoder_hold", "off") != "off" and vision.get("geometry_state") == "crossing"

    def _shortcut(self, vision):
        """Advance the ramp/shortcut phase; the shortcut steering while turning, else None."""
        mode, r = self.config.get("shortcut", "off"), self.received
        if mode == "off" or not r:
            self._ramp_phase = None
            return None
        here = (r["encoder_a"], r["encoder_b"])
        self._track_steering(here)
        self._run_mark = self._run_mark or here
        if self._slope == "up":
            self._climb_mark = here
        if self._ramp_mark is not None:
            self._ramp_travel = (abs(_delta(here[0], self._ramp_mark[0]))
                                 + abs(_delta(here[1], self._ramp_mark[1])))/2
        phase = self._ramp_phase
        if phase is None and mode == "start":   # calibration: turn as soon as the run starts
            phase, self._ramp_mark, self._ramp_travel, self._shortcut_cue = "turn", here, 0., "start"
            self._turn_ticks = self.config["shortcut_ticks"]
        elif phase is None and mode == "dash":  # always waiting for the dashes
            phase, self._ramp_mark, self._ramp_travel = "top", here, 0.
            self._right_only, self._dash, self._dash_seen, self._dash_predicted = 0, None, None, None
            self._left_gone = deque(maxlen=SHORTCUT_LEFT_GONE[1])
        elif phase in (None, "top") and mode == "ramp" and self._climb >= RAMP_BOOST and self._near_climb():
            phase = "climb"
        elif phase == "climb" and self._climb < CREST_BOOST:
            phase, self._ramp_mark, self._ramp_travel = "top", here, 0.
            self._right_only, self._dash, self._dash_seen, self._dash_predicted = 0, None, None, None
            self._left_gone = deque(maxlen=SHORTCUT_LEFT_GONE[1])
        elif phase == "top":
            frame, row = vision.get("captured_at"), vision.get("dash_row")
            if frame != self._shortcut_frame and type(frame) in (int, float):
                self._shortcut_frame = frame
                track = self._dash
                if row is not None and row >= DASH_SEEN_ROW:
                    self._dash_seen = frame
                    # one line approaching: consecutive frames, the row never jumping back
                    if track and 0 < frame-track[-1][0] <= .3 and row >= track[-1][1]-DASH_JITTER:
                        track = (track+[(frame, row)])[-DASH_FRAMES:]
                    else:
                        track = [(frame, row)]
                else:
                    track = None
                self._dash = track
                counts = self._ramp_travel >= SHORTCUT_MIN and vision.get("state") == "right"
                self._right_only = self._right_only+1 if counts else 0
                gone = getattr(self, "_left_gone", None)
                if gone is None:
                    gone = self._left_gone = deque(maxlen=SHORTCUT_LEFT_GONE[1])
                gone.append(vision.get("state") in ("right", "none"))  # SHORTCUT_LEFT_GONE
            need = SHORTCUT_MIN if mode == "ramp" else self._dash_rearm
            track, self._dash_predicted = self._dash, None
            if self._ramp_travel >= need and track and len(track) >= DASH_FRAMES and self._dash_allowed(here):
                (t0, r0), (t1, r1) = track[0], track[-1]
                rate = max(0., (r1-r0)/(t1-t0)) if t1 > t0 else 0.
                age = vision.get("frame_age_ms") or 0
                self._dash_predicted = r1+min(DASH_LEAD, rate*(age/1000+TURN_LAG))
            recent_dash = self._dash_seen is not None and type(frame) in (int, float) and frame-self._dash_seen <= DASH_MEMORY
            cue = None
            junction = self._junction_offset()
            in_window = junction is None or JUNCTION_WINDOW[0] <= junction <= JUNCTION_WINDOW[1]
            if in_window and self._dash_predicted is not None and self._dash_predicted >= self.config["shortcut_row"]:
                cue = "dash"
            elif in_window and mode == "ramp" and self._right_only >= SHORTCUT_FRAMES and not recent_dash:
                cue = "left_end"
            elif junction is not None and JUNCTION_FALLBACK <= junction <= JUNCTION_WINDOW[1] and self._near_climb_done():
                cue = "map"
            elif mode == "ramp" and self._ramp_travel > SHORTCUT_WINDOW:
                phase = None
            if cue and sum(getattr(self, "_left_gone", None) or ()) < SHORTCUT_LEFT_GONE[0]:
                cue = None  # SHORTCUT_LEFT_GONE: the left line is still there, so this is not the junction yet
            if cue:
                phase, self._ramp_mark, self._ramp_travel, self._shortcut_cue = "turn", here, 0., cue
                self._turn_heading = self._heading_turn()
                if self._turn_heading is not None:
                    self._turn_ticks = 2*self.config["shortcut_ticks"]  # limit only; the heading ends it
                    done = self._turned() >= self.config["shortcut_angle"]-self._turn_lead()
                else:
                    self._turn_ticks = self._remaining_turn()
                    done = self._turn_ticks < TURN_SKIP*self.config["shortcut_ticks"]
                if done:
                    phase, self._shortcut_cue = None, cue+"_done"  # vision already made the turn
                    self._end_turn(here)
        elif phase == "turn":
            turned = self._turned() if self._turn_heading is not None else None
            if (self._ramp_travel >= (self._turn_ticks or self.config["shortcut_ticks"])
                    or (turned is not None and turned >= self.config["shortcut_angle"]-self._turn_lead())):
                phase = "done" if mode == "start" else None
                self._end_turn(here)
        self._ramp_phase = phase
        return self.config["shortcut_turn"] if phase == "turn" else None

    def _junction_offset(self):
        """Signed ticks from the mapped junction (lap position 0), or None without a lap position."""
        if self._lap_pos is None or self.lap_map is None:
            return None
        lap = self.lap_map.lap
        return ((self._lap_pos+lap/2) % lap)-lap/2

    def _near_climb_done(self):
        """The map fallback only after this lap's climb (the top phase in ramp mode, or dash mode)."""
        return self.config.get("shortcut") == "dash" or self._ramp_phase == "top"

    def _near_climb(self):
        """True near the mapped climb, or when there is no confirmed lap position."""
        if self._lap_pos is None or self.lap_map is None:
            return True
        tracker = self.lap_map
        return any(abs(((p-self._lap_pos+tracker.lap/2) % tracker.lap)-tracker.lap/2) <= CLIMB_ZONE
                   for p in tracker.data["landmarks"].get("climb", []))

    def _dash_allowed(self, here):
        """Dash triggers only where the junction can be: level, after a climb or near the start."""
        turn = self.config["shortcut_turn"]
        servo = -turn if self.config.get("invert_steering") else turn
        travel = steer = 0.
        for step, part in reversed(self._steer_log):
            if travel >= AGAINST_TICKS:
                break
            travel, steer = travel+step, steer+part
        if travel and servo and -steer/travel*(1 if servo > 0 else -1) > AGAINST_TURN:
            return False  # turning hard the other way: a curve, not the junction
        if self._pitch is None:
            return True  # no IMU: as before
        if self._pitch >= CLIMB_TILT:
            return False
        def since(mark):
            return (abs(_delta(here[0], mark[0]))+abs(_delta(here[1], mark[1])))/2
        if self._climb_mark is not None:
            return since(self._climb_mark) <= SHORTCUT_WINDOW
        return since(self._run_mark) <= DASH_START

    def _track_steering(self, here):
        """Steering × distance over the last TURN_WINDOW ticks, in sent (servo) turn units."""
        if self._steer_at is not None:
            step = (abs(_delta(here[0], self._steer_at[0]))+abs(_delta(here[1], self._steer_at[1])))/2
            if step:
                self._steer_travel += step
                imu = getattr(self, "imu", None)
                yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
                if yaw is not None:
                    self._heading_log.append((self._steer_travel, yaw[1]))
                    while self._heading_log and self._steer_travel-self._heading_log[0][0] > HEADING_BACK[1]:
                        self._heading_log.popleft()
                entry = (step, step*self.commanded.get("turn", 0))
                self._steer_log.append(entry)
                self._steer_sum += entry[1]
                travel = sum(t for t, _ in self._steer_log)
                while self._steer_log and travel-self._steer_log[0][0] >= TURN_WINDOW:
                    old = self._steer_log.popleft()
                    travel -= old[0]
                    self._steer_sum -= old[1]
        self._steer_at = here

    def _heading_turn(self):
        """(approach heading, expected sign of the heading change) for a gyro-measured turn, or None."""
        angle, turn = self.config.get("shortcut_angle", 0), self.config["shortcut_turn"]
        imu = getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        back = [h for d, h in self._heading_log if HEADING_BACK[0] <= self._steer_travel-d <= HEADING_BACK[1]]
        if not angle or not turn or yaw is None or not back:
            return None
        servo = -turn if self.config.get("invert_steering") else turn
        return sum(back)/len(back), (1 if servo > 0 else -1)  # right turns read positive yaw

    def _turn_lead(self):
        """Degrees before shortcut_angle at which the turn is released."""
        imu = getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        return max(SHORTCUT_LEAD, LEAD_TIME*abs(yaw[0])) if yaw is not None else SHORTCUT_LEAD

    def _turned(self):
        """Degrees turned towards the shortcut since the approach, or None without the gyro."""
        imu = getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        if self._turn_heading is None or yaw is None:
            return None
        ref, sign = self._turn_heading
        return sign*(yaw[1]-ref)

    def _remaining_turn(self):
        """Shortcut turn distance left after the turning vision did on the way in."""
        ticks, turn = self.config["shortcut_ticks"], self.config["shortcut_turn"]
        servo = -turn if self.config.get("invert_steering") else turn
        if not turn or not ticks:
            return ticks
        done = max(0., self._steer_sum/(servo*ticks))  # same direction as the shortcut only
        return max(0., ticks*(1-done))

    def _end_turn(self, here):
        self._climb = 0.
        self._dash_rearm = DASH_REARM
        self._post_turn = self._dash_follow = here
        self._dash_last, self._dash_lateral, self._dash_heading = None, 0., None
        self._dash_integral, self._dash_time = 0., None
        if self._turn_heading is not None and self.config.get("shortcut") != "start":
            ref, sign = self._turn_heading
            self._dash_heading = ref+sign*self.config["shortcut_angle"]
        if self.config.get("shortcut") != "start":
            self._descent, self._descent_travel = here, 0.
            self._descent_level, self._descent_time = float(self.config["pwm"]), None
        # Without a fresh direction the controller holds its last turn, which would be
        # the full-lock shortcut turn: restart from centre instead.
        self._steering_sample = None
        self.commanded = dict(self.commanded, turn=0)
        self._steer_log.clear()
        self._steer_sum, self._turn_ticks, self._turn_heading = 0., None, None
        self._climb_mark = None  # the next shortcut needs the next climb

    def _turn_override(self, vision, now):
        turn = self._hold_override(vision, now)
        if turn is not None:
            self._curve_ff_turn = 0.  # a hold steers on its own (CURVE_FF only adds to the vision steering)
        return turn

    def _hold_override(self, vision, now):
        """Through a crossing, steer so both wheels cover the same distance: vision cannot
        steer there and the lines it sees swap sides. The encoder reference is taken when
        the hold starts; the integral keeps the trim and carries over to the next crossing."""
        shortcut = self._shortcut(vision)
        if shortcut is not None:
            self._straight = None
            return shortcut
        dash = self._dash_steer()
        if dash is not None:
            self._straight = None
            return dash
        ramp = self._ramp_steer()
        if ramp is not None:
            self._straight = None
            return ramp
        r = self.received
        if not self._straight_hold(vision) or not r:
            self._straight = None
            return None
        a, b = r["encoder_a"], r["encoder_b"]
        if self._straight is None:
            offset = self._heading_offset()
            if offset is not None:
                self._straight = dict(offset=offset, ref=self._heading_ref())
            else:
                self._straight = dict(a=a, b=b, time=now)
                return max(-STRAIGHT_LIMIT, min(STRAIGHT_LIMIT, self._straight_integral))
        s = self._straight
        if "offset" in s:
            imu = getattr(self, "imu", None)
            yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
            mapped = self.lap_map.heading(self._lap_pos) if self._lap_pos is not None else None
            if yaw is None or mapped is None:
                return 0
            target = mapped+s["offset"]
            if s.get("ref") is not None:  # CROSS_HOLD_BAND: within the band around the straight's heading before the crossing
                target = max(s["ref"]+CROSS_HOLD_BAND[0], min(s["ref"]+CROSS_HOLD_BAND[1], target))
            error = target-yaw[1]  # positive: the car points left of the mapped heading
            return max(-HEADING_LIMIT, min(HEADING_LIMIT, self._trim+HEADING_GAIN*error))
        ahead = _delta(a, s["a"])-_delta(b, s["b"])  # motor A ahead of motor B, in ticks
        if self.config["encoder_hold"] == "a_right":
            ahead = -ahead                            # now: left wheel ahead of the right
        dt = min(.1, max(0., now-s["time"]))
        s["time"] = now
        # Left wheel ahead = the car is curving right: steer left (negative).
        self._straight_integral = max(-STRAIGHT_LIMIT, min(STRAIGHT_LIMIT,
                                                           self._straight_integral-STRAIGHT_INTEGRAL*ahead*dt))
        return max(-STRAIGHT_LIMIT, min(STRAIGHT_LIMIT, -STRAIGHT_GAIN*ahead+self._straight_integral))

    def _dash_steer(self):
        """Gyro steering on the shortcut lane (DASH_LATERAL): its heading plus a bias towards the
        dashed centre line; None outside that stretch or without the gyro."""
        imu = getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        if self._dash_follow is None or self._dash_heading is None or yaw is None:
            self._dash_target = None
            return None
        bias = (max(-DASH_LATERAL_MAX, min(DASH_LATERAL_MAX, DASH_LATERAL*self._dash_lateral))
                * max(0., 1-abs(yaw[0])/DASH_BIAS_YAW))
        self._dash_target = self._dash_heading+bias  # line to the right (near > 0): head right
        speed = self.wheel_speed or 0.
        gain = DASH_GAIN*(1. if speed <= DASH_GAIN_SPEED else DASH_GAIN_SPEED/speed)
        error, now = self._dash_target-yaw[1], self.clock()
        dt = 0. if self._dash_time is None else min(.1, max(0., now-self._dash_time))
        self._dash_time = now
        if abs(error) < DASH_I_BAND:  # the trim from the floor's straights does not fit here (DASH_KI)
            self._dash_integral = max(-DASH_I_LIMIT, min(DASH_I_LIMIT, self._dash_integral+DASH_KI*error*dt))
        turn = self._trim+self._dash_integral+gain*error-DASH_DAMP*yaw[0]
        return max(-DASH_STEER_LIMIT, min(DASH_STEER_LIMIT, turn))

    def _track_heading(self):
        """Record gyro heading minus mapped heading against distance, for the hold offset."""
        tracker, imu = self.lap_map, getattr(self, "imu", None)
        yaw = imu.current_yaw() if imu and hasattr(imu, "current_yaw") else None
        if tracker is None or yaw is None or self._lap_pos is None:
            return
        mapped = tracker.heading(self._lap_pos)
        inside = mapped is not None and RAMP_MAP_REF[0] <= self._lap_pos <= RAMP_MAP_REF[1]
        if inside and not self._ramp_ref_in:
            self._ramp_ref = []  # a new pass (RAMP_MAP), also through a crossing hold
        if inside:
            self._ramp_ref.append(yaw[1]-mapped)
        self._ramp_ref_in = inside
        if self._straight is not None:
            return
        curvature = tracker.data["curvature"][int(self._lap_pos//tracker.data["bin"]) % len(tracker.data["curvature"])]
        if (curvature < TRIM_CURVATURE and self._development_control_mode == "vision" and self._slope is None
                and self.wheel_speed is not None and self.wheel_speed > 1000 and abs(yaw[0]) < 4):
            ff = -self._curve_ff_turn if self.config.get("invert_steering") else self._curve_ff_turn
            self._trim += TRIM_RATE*(self.commanded.get("turn", 0)-ff-self._trim)  # sent turn less CURVE_FF
        if mapped is not None:
            self._heading_diff.append((self._steer_travel, yaw[1]-mapped, yaw[1]))
            while self._heading_diff and self._steer_travel-self._heading_diff[0][0] > HEADING_REF[1]:
                self._heading_diff.popleft()

    def _heading_offset(self):
        if self.lap_map is None or self._lap_pos is None or self.lap_map.heading(self._lap_pos) is None:
            return None
        values = sorted(d for t, d, _ in self._heading_diff if HEADING_REF[0] <= self._steer_travel-t <= HEADING_REF[1])
        return values[len(values)//2] if len(values) >= 20 else None

    def _heading_ref(self):
        """CROSS_HOLD_BAND: the median gyro heading over CROSS_HOLD_REF before here (the straight into the crossing), or None."""
        values = sorted(y for t, _, y in self._heading_diff if CROSS_HOLD_REF[0] <= self._steer_travel-t <= CROSS_HOLD_REF[1])
        return values[len(values)//2] if len(values) >= 12 else None

    def _trace(self, event, **values):
        # Bounded in-memory diagnostics only; no file/network work in control.
        if self._trace_started_at is None or len(self._startup_trace) >= 160:
            return
        elapsed = self.clock()-self._trace_started_at
        if 0 <= elapsed <= 3:
            self._startup_trace.append(dict(ms=round(elapsed*1000, 2), event=event, **values))

    def _write(self, data):
        super()._write(data)
        # the firmware ramps towards each new command from where it is (MAP_LEAD)
        if not hasattr(self, "_fw_time"):
            return  # the UART thread starts in the base __init__, before these fields exist
        self._firmware_step(self.clock())
        self._fw_cmd = (self.commanded or {}).get("pwm", 0) if self.active else 0
        self._trace("tx", packet=data.decode("ascii", errors="replace").strip(),
                    commanded=dict(self.commanded))

    def _receive(self, now):
        previous = self.last_status
        super()._receive(now)
        if self.last_status != previous:
            self._trace("rx", vehicle=dict(self.received))
            r, log = self.received, self._encoder_log
            log.append((now, r["encoder_a"], r["encoder_b"]))
            while len(log) > 2 and now-log[1][0] >= SPEED_WINDOW:
                log.popleft()
            t0, a0, b0 = log[0]
            if now-t0 >= .1:
                self.wheel_speed = (_delta(r["encoder_a"], a0)+_delta(r["encoder_b"], b0))/2/(now-t0)

    def run_log(self, back=0):
        """back=0: the current/last run; back=n: the n-th run before it (up to PAST_LOGS)."""
        with self.lock:
            if back:
                past = list(self._past_logs)
                return past[-back] if back <= len(past) else dict(run_id=None, active=False, entries=[])
            return dict(run_id=self.run_id, active=self.active, started=self._run_started_wall,
                        firmware=self._run_firmware, entries=list(self._run_log), heading_syncs=list(self._sync_log),
                        **self._lap_summary())

    def _lap_summary(self):
        """Sensor passes (seconds into the run) and the lap times between them."""
        marks = self._lap_marks
        return dict(sensor_passes=[round(r, 3) for _, r in marks],
                    laps=[round(b[0]-a[0], 3) for a, b in zip(marks, marks[1:])])

    def _sensor_pass(self, at):
        """The bumper has just hidden the timing sensor (frame time at): a lap mark and a landmark."""
        tracker = self.lap_map
        marks = tracker.data["landmarks"].get("sensor", []) if tracker is not None else []
        if marks and self._lap_pos is not None:
            zone, lap = (SENSOR_ZONE if self._lap_marks else SENSOR_FIRST_ZONE), tracker.lap
            if not any(abs(((self._lap_pos-p+lap/2) % lap)-lap/2) <= zone for p in marks):
                return  # not where the sensor is
        self._lap_marks.append((at, at-self._run_started_at))
        self._sensor_event = at

    def startup_snapshot(self):
        with self.lock:
            return dict(run_id=self.run_id, window_ms=3000,
                        capture_complete=self._trace_started_at is not None and
                        self.clock()-self._trace_started_at > 3,
                        events=deepcopy(self._startup_trace))

    def _vision_action(self, vision, now):
        if not self.active:
            return "drive", ""
        # Keep the original frame for stop diagnostics; only this bounded step's
        # private sample is adapted for the common steering/output controller.
        self._last_vision = dict(vision)
        count, at = vision.get("sensor_passes"), vision.get("sensor_passed_at")
        if type(count) is int:
            if self._sensor_count is not None and count > self._sensor_count and type(at) in (int, float):
                self._sensor_pass(at)
            self._sensor_count = count
        r = self.received
        follow = False  # no figure-8 crossing here: follow the lines instead of a crossing hold
        if self._post_turn is not None and r:
            travelled = (abs(_delta(r["encoder_a"], self._post_turn[0]))
                         + abs(_delta(r["encoder_b"], self._post_turn[1])))/2
            if travelled > POST_TURN:
                self._post_turn = None
            else:
                follow = True
        if self._pitch is not None and abs(self._pitch) >= CLIMB_TILT:
            follow = True  # on a slope (RAMP_CROSSING)
        crossing_now = vision.get("geometry_state") in ("crossing", "island")
        if self._lap_pos is not None and self.lap_map is not None:
            lap = self.lap_map.lap
            offsets = [((self._lap_pos-p+lap/2) % lap)-lap/2 for p in self.lap_map.data["landmarks"].get("crossing", [])]
            near = any(CROSSING_ZONE[0] <= o <= CROSSING_ZONE[1] for o in offsets)
            if crossing_now and not self._hold_was:
                self._hold_near = near  # where this hold started
            keep = (self._hold_near and any(CROSSING_ZONE[0] <= o <= CROSSING_KEEP for o in offsets)
                    and not self._corner_ahead())  # CROSSING_CORNER
            if not (near and (self._hold_near or not self._hold_was)) and not keep:
                follow = True  # not a mapped figure-8 crossing
        self._hold_was = crossing_now
        if follow and vision.get("geometry_state") in ("crossing", "island"):
            # Also without a line: the island guide must not steer up here (dash fragments
            # read as a V); no line means no new direction, as anywhere else.
            line_state = vision.get("line_state")
            vision["preview_correction"] = vision["line_correction"]
            vision["geometry_state"] = "tracked" if line_state in ("left", "right") else line_state
        captured = vision.get("captured_at")
        if (vision.get("geometry_state") == "island" and self._dash_seen is not None
                and type(captured) in (int, float) and 0 <= captured-self._dash_seen <= DASH_NEAR):
            vision["geometry_state"] = "crossing"  # dash fragments, not a figure-8 island
        forced = self._island_forced_side()
        force = getattr(self, "island_force", None)  # cv-drive server: Preview.set_island_force
        if callable(force):
            force(forced)  # ISLAND_FORCE: lane_cv passes this V on that side
        recheck = getattr(self, "side_recheck", None)  # cv-drive server: Preview.set_side_recheck
        if callable(recheck):
            recheck(self._side_recheck_zone())  # SIDE_RECHECK (lane_cv): crossing 2 → tunnel 2 only
        if (vision.get("geometry_state") == "island" and forced
                and type(vision.get("preview_correction")) in (int, float)
                and vision["preview_correction"]*(1 if forced == "right" else -1) < 0):
            vision["geometry_state"] = "crossing"  # ISLAND_RIGHT/LEFT: hold the heading rather than pass on the other side
        travelled = 0.
        if self._dash_follow is not None and r:
            travelled = (abs(_delta(r["encoder_a"], self._dash_follow[0]))
                         + abs(_delta(r["encoder_b"], self._dash_follow[1])))/2
            if (travelled > DASH_FOLLOW or self._slope is not None or self._map_descent()
                    or (self._pitch is not None and abs(self._pitch) >= CLIMB_TILT)):
                # the descent: lane lines again
                self._dash_follow = self._dash_last = self._dash_heading = self._dash_target = None
                self._dash_integral, self._dash_time = 0., None
        if self._dash_follow is not None and type(captured) in (int, float):
            dash, near = vision.get("dash_correction"), vision.get("dash_near")
            if travelled < DASH_SETTLE:
                dash = near = None  # the junction's dashed lane edge (DASH_SETTLE)
            if type(dash) in (int, float):
                self._dash_last = (captured, dash, near)
            elif self._dash_last is not None and 0 <= captured-self._dash_last[0] <= DASH_GAP:
                dash, near = self._dash_last[1], self._dash_last[2]
            else:
                near = None
            self._dash_lateral = near if type(near) in (int, float) else 0.
            if self._dash_heading is not None:
                vision["geometry_state"] = "dash"  # steered on the gyro by _dash_steer
            elif type(dash) in (int, float):
                vision["preview_correction"], vision["geometry_state"] = dash, "dash"
        shift = self._tunnel2_bias()  # TUNNEL2_LEFT: line following only, not the island guide or a hold
        if (shift and vision.get("geometry_state") not in ("crossing", "island", "dash")
                and type(vision.get("preview_correction")) in (int, float)):
            vision["preview_correction"] = max(-100., min(100., vision["preview_correction"]+shift))
        value = vision.get("preview_correction")
        captured, seq, age = (vision.get(key) for key in ("captured_at", "seq", "frame_age_ms"))
        usable = (vision.get("camera_state") == "running"
                  and type(value) in (int, float) and math.isfinite(value) and -100 <= value <= 100
                  and type(captured) in (int, float) and math.isfinite(captured)
                  and type(age) in (int, float) and math.isfinite(age) and 0 <= age <= 300
                  and type(seq) is int)
        old = self._steering_sample
        new = usable and (old is None or captured > old["captured_at"])
        if new:
            value = self._lean_speed(value, vision)  # LEAN_SPEED
            self._steering_sample = dict(correction=value, captured_at=captured, seq=seq,
                                         settings=vision.get("settings", {"deadband": 3}))
            # Returning from a hold must not introduce an old derivative kick.
            if self._development_control_mode in ("hold", "centred"):
                self.previous_error = self.previous_time = None
                self.filtered_derivative = 0.
        if self._ramp_phase == "turn":
            self._development_control_mode = "shortcut"
            self.message = "研發運行中：坡頂捷徑左轉，依編碼器距離轉完後交回影像。"
        elif self._dash_follow is not None and self._dash_heading is not None:
            self._development_control_mode = "dash"
            self.message = "研發運行中：捷徑車道依陀螺儀維持車道方向，並往中央虛線靠。"
        elif self._ramp_hold is not None:
            self._development_control_mode = "ramp"
            self.message = "研發運行中：坡腳卡住，依陀螺儀把車頭轉到坡道方向。"
        elif usable and self._steering_sample and captured == self._steering_sample["captured_at"]:
            if self._straight_hold(vision):
                self._development_control_mode = "straight"
                self.message = "研發運行中：路口直行，依左右輪編碼器鎖直線。"
            else:
                state = vision.get("geometry_state")
                self._development_control_mode = ("single" if state == "tracked" else "island" if state == "island"
                                                  else "dash" if state == "dash" else "vision")
                self.message = "研發運行中：依新辨識更新轉向；車道品質不會觸發停車。"
        else:
            self._development_control_mode = "hold" if self._steering_sample else "centred"
            self.message = ("研發運行中：無新方向，保持上一次轉向與 PWM；需手動停止。"
                            if self._steering_sample else
                            "研發運行中：尚無方向，方向置中並持續輸出 PWM；需手動停止。")
        sample = self._steering_sample or dict(correction=0., captured_at=self._run_started_at,
                                               seq=0, settings={"deadband": 3})
        # A held frame key preserves the actual previous turn, including its PD
        # result; it does not repeatedly recompute an old correction as new data.
        vision.update(sample)
        return "drive", ""

    def start_auto(self, owner, stop_epoch=None, sprint=False):
        with self.lock:
            if type(stop_epoch) is not int or stop_epoch != self.stop_epoch:
                raise ValueError("停止狀態已變更，請重新按開始。")
            if not isinstance(owner, str) or not 16 <= len(owner) <= 128:
                raise ValueError("缺少網頁控制識別碼。")
            if self.active:
                raise ValueError("已有測試運行中。")
            if not self._ready(self.clock()):
                raise ValueError("請先連接 UART 並等待車端就緒；已鎖定時按「重新就緒」。")
            self.active, self.owner = True, owner
            # Browser presence is not the run lifetime in this operator-latched
            # mode. Serial ACKs and firmware watchdogs remain independent.
            self.lease_until = math.inf
            self._run_started_at = self.clock()
            self._steering_sample = None
            self._development_control_mode = "centred"
            self.previous_error = self.previous_time = self.last_frame = None
            self.filtered_derivative = 0.
            self._straight, self._straight_integral = None, 0.
            self._climb, self._climb_time, self._foot = 0., None, False
            self._ramp_hold, self._ramp_done = None, False
            self._ramp_phase, self._ramp_mark, self._ramp_travel = None, None, 0.
            self._right_only, self._shortcut_frame = 0, None
            self._dash = self._dash_seen = self._dash_predicted = self._shortcut_cue = None
            self._dash_rearm, self._post_turn = 0, None
            self._dash_follow = self._dash_last = self._dash_heading = self._dash_target = None
            self._dash_lateral = 0.
            self._dash_integral, self._dash_time = 0., None
            self._curve_ff_turn = 0.
            self._steer_log.clear()
            self._steer_sum, self._steer_at, self._turn_ticks = 0., None, None
            self._heading_log.clear()
            self._heading_diff.clear()
            self._hold_was = self._hold_near = False
            self._steer_travel, self._turn_heading = 0., None
            self._run_mark = self._climb_mark = None
            if self.lap_map is not None:
                # Runs start on the usual start line (three runs: 0.4-1.5k ticks off at the first
                # crossing), so the map speed applies from the start; landmarks still correct it.
                self.lap_map.reset()
                self.lap_map.confirmed = True
            imu = getattr(self, "imu", None)
            if imu and hasattr(imu, "take_stats"):
                imu.take_stats()  # the run log's first entry starts with this run
            standing = imu.current_pitch() if imu else None
            self._pitch_zero = standing if standing is not None and abs(standing) <= PITCH_ZERO_MAX else None
            self._lap_pos = self._map_target = None
            self._map_level, self._map_time, self._map_prev = 0., None, (None, None, False, False)
            self._resume_at = None  # RESUME_SOFT: only after 繼續
            r = self.received
            self._sprint = (dict(start=(r["encoder_a"], r["encoder_b"]) if r else None, gate=None, brake=False)
                            if sprint else None)  # SPRINT
            self._sprint_halt = False
            self._launching = not sprint  # LAUNCH (a sprint is at SPRINT_PWM anyway)
            self._map_saved = None
            self._hold_speed = self._hold_end = None
            self._descent, self._descent_travel = None, 0.
            self._slope = self._braking = self._slope_exit = self._down_ended = None
            self._pitch_history.clear()
            self._brake_stuck = False
            if self._run_log:
                self._past_logs.append(dict(run_id=self.run_id, active=False, started=self._run_started_wall,
                                            firmware=self._run_firmware, entries=list(self._run_log),
                                            heading_syncs=list(self._sync_log), **self._lap_summary()))
            self._sync_state, self._sync_log = {}, []  # HEADING_SYNC
            self._sensor_count, self._lap_marks, self._sensor_event = None, [], None
            self._run_started_wall = time.time()  # after the previous run kept its own start
            self._run_firmware = getattr(self, "firmware", None)  # identity version (vehicle.IDENTITIES)
            self._run_log = deque(maxlen=LOG_LENGTH)
            self.run_id += 1
            self._trace_started_at = self.clock()
            self._startup_trace = []
            self._trace("start", config=dict(self.config), vehicle=dict(self.received))
            self.message = "研發測試已開始，持續輸出 PWM；使用立即停車結束。"

    def _resumable(self):
        """RESUME: a stopped run whose lap position is still known."""
        tracker = self.lap_map
        return bool(not self.active and self._run_log and tracker is not None and tracker.pos is not None
                    and tracker.confirmed)

    def resume_auto(self, owner, stop_epoch=None):
        """RESUME (2026-11-23, the user: continue after a stop): like start_auto, but the run goes on where it
        stopped. The lap position and its syncs, the run log and lap marks, the ramp/shortcut phase, the learned
        trim and heading offsets are kept; only the steering/speed controllers' short-term state starts over. The
        car is assumed to stand where it stopped (encoder movement while stopped is still counted; a jump over
        RESUME_MAX_MOVE, e.g. counters reset, is dropped)."""
        with self.lock:
            if type(stop_epoch) is not int or stop_epoch != self.stop_epoch:
                raise ValueError("停止狀態已變更，請重新按繼續。")
            if not isinstance(owner, str) or not 16 <= len(owner) <= 128:
                raise ValueError("缺少網頁控制識別碼。")
            if self.active:
                raise ValueError("已有測試運行中。")
            if not self._resumable():
                raise ValueError("沒有可繼續的運行（圈位未知），請按「開始輸出 PWM」重新起步。")
            if not self._ready(self.clock()):
                raise ValueError("請先連接 UART 並等待車端就緒；已鎖定時按「重新就緒」。")
            tracker, r = self.lap_map, self.received
            if r and tracker.at is not None:
                moved = (abs(_delta(r["encoder_a"], tracker.at[0]))+abs(_delta(r["encoder_b"], tracker.at[1])))/2
                if moved > RESUME_MAX_MOVE:
                    tracker.at = None  # counters reset or not the same place: keep the position as it was
            self.active, self.owner = True, owner
            self.lease_until = math.inf
            self._steering_sample = None
            self._development_control_mode = "centred"
            self.previous_error = self.previous_time = self.last_frame = None
            self.filtered_derivative = 0.
            self._straight, self._straight_integral = None, 0.
            # the climb boost (_climb, _foot) is kept: reset to 0 on the ramp, it read as past the crest, the phase went
            # to "top" and the crest sync put the position 8k ahead (2026-11-23: the car then missed the shortcut)
            self._climb_time = None
            self._ramp_hold = None
            self._dash_integral, self._dash_time = 0., None
            self._curve_ff_turn = 0.
            self._steer_log.clear()
            self._steer_sum, self._steer_at = 0., None
            self._map_level, self._map_time = 0., None
            self._hold_speed = self._hold_end = None
            self._braking, self._brake_stuck = None, False
            self._trace_started_at = self.clock()
            self._startup_trace = []
            self._resume_at = (r["encoder_a"], r["encoder_b"]) if r else None  # RESUME_SOFT
            self._sprint = None  # SPRINT: a resume is never a sprint
            self._launching = False  # LAUNCH: a resume starts softly (RESUME_SOFT)
            self._trace("resume", config=dict(self.config), vehicle=dict(self.received),
                        lap_pos=None if tracker.pos is None else round(tracker.pos))
            self.message = f"研發測試從圈位 {round(tracker.pos)} 繼續；使用立即停車結束。"

    def heartbeat(self, owner):
        # Retained as a compatible status API; it cannot shorten an unleased run.
        return None

    def _halt(self, reason):
        try:
            super()._halt(reason)
        finally:
            self._steering_sample = None
            self._straight = None
            self._development_control_mode = "stopped"
            if reason != "UART 已中斷。":  # AUTO_REARM: not the operator's (or rearm's own) disconnect
                self._auto_rearm_at = self.clock()+AUTO_REARM_DELAY

    def connect(self):
        with self.lock:
            self._auto_rearm_at = None
            self._auto_connect_at = None
            super().connect()

    def disconnect(self):
        with self.lock:
            self._auto_connect_at = None
            super().disconnect()

    def step(self, now=None):
        super().step(now)
        with self.lock:
            if getattr(self, "_sprint_halt", False):
                self._sprint_halt = False
                if self.active:
                    self._halt("直線衝刺完成，已停車。")  # SPRINT
            if self.active:
                return
            now = self.clock()
            at = getattr(self, "_auto_rearm_at", None)
            if at is not None and now >= at:
                r = self.received
                if self.link != "connected" or now-at > AUTO_REARM_WAIT:
                    self._auto_rearm_at = None
                elif r and r["state"] == 0:
                    self._auto_rearm_at = None
                    try:
                        self.rearm()  # AUTO_REARM
                        self.message = "已停車並自動重新就緒；可按「開始」或「繼續」。"
                    except (ValueError, OSError) as exc:
                        self.message = f"自動重新就緒失敗：{exc}"
            if self.link == "error":  # AUTO_CONNECT: retry a broken link, never an operator disconnect
                retry = getattr(self, "_auto_connect_at", None)
                if retry is None:
                    self._auto_connect_at = now+AUTO_CONNECT_RETRY
                elif now >= retry:
                    self._auto_connect_at = None
                    try:
                        self.serial = None
                        self.connect()
                    except Exception as exc:
                        self._auto_connect_at = now+AUTO_CONNECT_RETRY
                        self.message = f"UART 自動重新連接失敗：{exc}"

    def snapshot(self):
        with self.lock:
            result = super().snapshot()
            result.update(development_mode=True, requires_browser_heartbeat=False,
                          can_start=bool(self._ready(self.clock()) and not self.active),
                          can_resume=bool(self._ready(self.clock()) and self._resumable()),
                          sprint=bool(self.active and getattr(self, "_sprint", None) is not None),
                          resume_pos=None if self.active or self.lap_map is None or self.lap_map.pos is None
                          else round(self.lap_map.pos),
                          control_mode=self._development_control_mode if self.active else "stopped",
                          vision_waiting=False, vision_wait_reason="", vision_wait_deadline_ms=None,
                          wheel_speed=None if self.wheel_speed is None else round(self.wheel_speed),
                          ramp_phase=self._ramp_phase if self.active else None,
                          ramp_travel=round(self._ramp_travel), shortcut_cue=self._shortcut_cue,
                          turn_ticks=None if self._turn_ticks is None else round(self._turn_ticks),
                          turned_deg=None if self._turned() is None or not self.active else round(self._turned()),
                          lap_pos=None if self._lap_pos is None or not self.active else round(self._lap_pos),
                          lap_length=None if self.lap_map is None else self.lap_map.lap,
                          map_target=None if self._map_target is None or not self.active else round(self._map_target),
                          descent_travel=round(self._descent_travel) if self.active and self._descent else None,
                          slope=self._slope if self.active else None, braking=bool(self.active and self._braking),
                          dash_predicted=None if self._dash_predicted is None else round(self._dash_predicted, 3),
                          lap_timer=dict(self._lap_summary(), current=round(self.clock()-self._lap_marks[-1][0], 1)
                                         if self._lap_marks and self.active else None))
            return result
