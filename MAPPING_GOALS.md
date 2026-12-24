# Mapping Tommy's home: goals, current state and log

Kept up to date while working: every failure goes in the log, and anything
we stop using goes under "Stopped using", with the date and why.

## Goal

A reusable Tommy utility that maps the flat on its own: start mapping mode,
run one command, get a saved map (Nav2 map plus slam_toolbox posegraph).

## Requirements (from Jesse)

- Gentle on the 44-year-old plastic gears: slow, smooth, no pushing against jams.
- Plan with Tommy's real shape: the tray overhangs 31 cm ahead of the turning
  point, 34.5 cm wide; never treat it as a disc.
- Curves are fine for now. The real problem is door lips: crossing at an angle
  catches the castor (handle later; no extra obstacle allowance for doors).
- The lidar maps; the depth sensor avoids low obstacles (to 1 m).
- Stock everything (apt ROS 2 Jazzy / Nav2, unmodified); our own code only in
  Tommy / depth_floor_filter, in Python, with good comments; dependencies in
  package.xml; anything generated comes with its recipe.
- Test each piece on its own before combining; one change at a time.

## Testing rules (learned the hard way)

- Depth false obstacles: judge only the filter's output after voting
  (/depth_floor_filter/obstacles) and the costmaps, while Tommy MOVES.
  The filter keeps a mark only if its 2 cm room cell was an obstacle in 4
  of the last 5 pictures; standing still, sensor errors pass that every
  time. Read depth_floor_filter (node.py, floor.py, votes.py) in full
  before proposing any change to it. Known A010 errors: floor reads as
  rising past ~1 m; the dark rug reads short (ramp, edge 2.5-3 cm high).
- If Tommy is moved by hand, SLAM doesn't know. Restart it at a known pose
  or start a fresh map, and check the live scan lines up, before planning,
  driving or saving. Never save over the last good map.
- Test each helper script on its own (start, stop early, check it saved)
  before using it in a run.

## Current setup (mapping mode: `bringup_launch.py mapping:=true`)

| Piece | What | Ours or stock |
|---|---|---|
| SLAM | one slam_toolbox, every scan; its map is the one saved | stock, our config |
| Planner | Smac State Lattice, Nav2's sample 0.5 m diff lattice, defaults except max_planning_time 2 s | stock |
| Controller | Regulated Pure Pursuit, slow, rotate-to-heading | stock, our config |
| Navigator | Tommy's navigate_spin_only.xml (same as normal mode) | stock BT nodes |
| Explorer | tools/frontier_explorer.py | ours |
| Lattice recipe | tools/make_lattice.py (not in use; makes no-curve lattices) | ours |

## Test ladder

1. Planner alone, no driving: plans with the real footprint. PASS (2026-12-23)
2. Explorer goal choice, dry run: goals face the unknown, unreachable skipped. PASS (2026-12-23)
3. One drive to one goal: smooth, no twitching. PASS (2026-12-23); goal
   aborted when the frontier got mapped on the way (expected).
4. 3-minute explore run. FAIL (2026-12-23, "Start occupied" at a door), see log.
   Retried after the behaviour changes: runs the full 3 minutes and reaches
   about 6 m from the studio, but 4 of 9 goals fail (see log). PARTIAL.
5. Full flat.

## Stopped using

- 2026-12-23 tools/explore.py (my first explorer, own driving code): replaced;
  kept as tools/old_explore.py for its visit-a-room mode.
- 2026-12-23 tools/doors.py: unused once driving went to the planner. Deleted.
- 2026-12-23 explore_lite (m-explore-ros2) and my C++ patch to it: C++, and a
  patched third-party package. Ideas ported to frontier_explorer.py. Deleted.
- 2026-12-23 Rotation Shim controller + 1 s replanning tree: caused twitching
  (two turning rules fighting, a new path every second). Removed from config;
  the apt package ros-jazzy-nav2-rotation-shim-controller can be uninstalled.
- 2026-12-23 Custom no-curve lattice (spin + straight only): Jesse chose stock
  curves for now. Recipe kept in tools/make_lattice.py.
- 2026-12-23 NavFn in mapping mode: treats Tommy as a disc.

- 2026-12-23 The second ("mapper") SLAM taking still scans only, and
  tools/still_scans.py: its map was far worse than the main SLAM's (4,337
  free / 442 wall cells against 9,126 / 1,686 on the same run: wedges with
  broken walls against a recognisable floor plan). Back to one slam_toolbox,
  as Nav2 normally runs it. still_scans.py deleted.

- 2026-12-23 Depth layer in the GLOBAL costmap (Jesse agreed: the depth
  sensor is for avoiding things right in front). Its marks are lethal like
  the lidar's but only clear when the depth sensor (1 m reach) sees that
  floor again, and the lidar can't clear them, so a false rug-edge reading
  stayed as a wall across a doorway in the planner's map. Depth is now in
  the local costmap only. Why rugs were never a problem before: until this
  morning (commit a49fdfa) navigation was lidar only; the lidar at 15 cm
  can't see a 7 mm rug.

## Failure log

- 2026-12-23 First drive with Rotation Shim + RPP: twitching. Cause: shim and
  RPP each had their own turn-on-the-spot rule, and the tree replanned every
  second. Lesson: I built the chain without testing its stages together.
- 2026-12-23 My drive test script didn't cancel its goal when stopped; Tommy
  kept driving until I cancelled by hand. Fixed: drive1.py cancels on Ctrl-C,
  kill and a time limit.
- 2026-12-23 No-curve lattice paths zigzagged between its 16 headings, with
  tiny 7-10 cm hops. Superseded by going to stock curves.
- 2026-12-23 3-minute explore run: first goal fine, then every plan failed
  with "Start occupied": the SLAM map has wall cells under the tray's
  front-left corner (20-30 cm ahead, 15-25 cm left) where the live lidar sees
  nothing. My explorer then blacklisted all 10 frontiers and said the map was
  finished. Two problems:
  a. explorer bug: a failure about the start must not blacklist frontiers;
  b. the wall cells are real: the open bedroom door, beside the tray's
     front-left corner (Jesse confirmed). It sits about 63 degrees to the left,
     outside the lidar's 90 degree view, so only SLAM's memory (global
     costmap) has it; the live view (local costmap) doesn't. The planner was
     right to refuse to start.
  c. still to find out: why the robot ended up with its tray against the
     door. Suspects: Regulated Pure Pursuit cutting inside the planned path,
     and its collision check using the local costmap, which can't see beside
     the tray. Need the planned path vs the driven path to tell.
  d. Why the planner wouldn't move it, with plenty of room behind and to the
     right (Jesse's photo): Smac checks the footprint at the start before
     searching at all, on 5 cm cells, and the jamb's cells (the map draws it
     about 10 cm deep) overlapped the tray's front edge, so "Start occupied"
     and no search. Getting unstuck is the navigator's job (recovery
     behaviours), but Tommy's tree has BackUp commented out, and my explorer
     asked the planner directly, so no recovery ran. Fixed by hand: Nav2's
     BackUp, 15 cm at 3 cm/s; the planner then planned at once.
  Changes made (not yet tested on a run):
  - frontier_explorer.py: "Start occupied" (planner error 205) now means
    back up 15 cm with Nav2's BackUp, at most twice in a row, then stop as
    stuck; it never blacklists frontiers for it.
  - navigate_spin_only.xml (normal and mapping mode): the stock BackUp
    recovery is back on, 15 cm at 3 cm/s (was commented out). Takes effect
    on the next bringup restart.
- 2026-12-23 Jesse moved Tommy by hand after that, so SLAM's position is
  suspect until mapping restarts.

- 2026-12-23 Look-around spin "exceeded time allowance": the wheels didn't
  turn at all after Jesse moved Tommy by hand; a 2 s test turn worked
  minutes later. Cause unknown (motor power?).
- 2026-12-23 Second 3-minute run (behaviour changes in). Jesse watched: it
  went round the bedroom and bathroom entries, to the end of the hall,
  turned for the kitchen (someone walked past and blocked it), then turned
  towards the lounge. 9 goals, 4 mapped
  on the way (good), 2 "no progress for 30 s", 2 "navigator couldn't get
  there", 1 skipped. In the navigator log: Regulated Pure Pursuit "detected
  collision ahead" 12 times, planner "no valid path found" 24 times;
  recoveries ran (wait 18, backup 4, spin 4: 3 completed). The saved map
  (mapper, still scans only) is a set of wedge-shaped views with thin,
  broken walls. My path recorder crashed on stop (ROS's own Ctrl-C handler)
  before saving: no planned-vs-driven data. Fix the recorder first.

- 2026-12-23 Full run (30 min limit), single SLAM, continuing from the saved
  map. Jesse saw it stuck on a carpet edge for a while with the wheels
  spinning: Nav2 doesn't notice (its progress check uses wheel odometry,
  which keeps counting). Idea: compare wheel travel with the lidar scan; on
  slip, stop, back up 10 cm, turn 20 degrees, retry (not built yet).
  The run ended after about 6.5 minutes with "no frontiers left" because it
  had given up on all of them: 12 goals sent, 1 mapped on the way, 4 "no
  progress for 30 s", 7 "navigator couldn't get there"; 8 more skipped.
  Navigator log: Regulated Pure Pursuit "detected collision ahead!" 38
  times (the main cause), planner "no valid path found" 47 (retries after
  those). Recoveries ran: backup 8, spin 8. Path record: Tommy stayed
  within 25 cm of the plan it was following. Map grew, not complete.
  (I first told Jesse the slip was logged here before I had written it.)
  Where the 38 "collision ahead" stops were (path record + nav.log):
  - 21 in the lounge next to furniture (lidar walls within 60 cm, no
    depth-only marks): a real tight spot. Likely Pure Pursuit cutting the
    corner (40 cm lookahead) so its own collision check hits what the
    planner's path avoided; it replanned the same path and stopped again.
  - 8 on open floor between the hall and the lounge, and 6 at the end of
    the hall: obstacle cells only the depth sensor marked (19 and 62 cells)
    on floor the lidar sees as free. Real low things or false marks (rug
    edges?): asked Jesse what's there.
  Jesse: books with boots and a jacket on top beside the end of the hall
  runner, a bare wood strip, then the lounge rug. Stationary depth check
  (edges.py, Tommy on the runner facing the lounge): books and the door
  frame marked (real, 18-34 cm tall); the runner end and the rug edge NOT
  marked; the middle floor reads 0-1.6 cm up to 1.1 m. A small 2-4 cm
  patch at 0.20-0.30 m, inside the footprint (near-range noise?). So the
  false marks during the run probably came while moving or tilting on the
  edges, not from the edges themselves. Next: record while crossing.
  Correction: Jesse measured the runner end at ~0.91 m from the wheels and
  the lounge rug edge at ~1.6 m, so the 1.6 cm "hump" was the runner end.
  Crossing test (cross.py, stock DriveOnHeading, 0.8 m at 4 cm/s): drove
  straight, succeeded, no slip; gyro tilt under 1 degree; no depth marks
  while crossing the runner end. Wheels against SLAM differed by 2-5 cm in
  steps (SLAM updates in jumps), so a slip check needs a margin above that.
  Then, 0.85-0.95 m from the lounge rug edge: 60-130 points marked. The rug
  edge reads 4-5 cm above the wood floor's fitted plane; the filter (fits
  the floor each frame, so tilt is handled) marks anything 1 cm above it.
  So the false-ish marks are the lounge rug edge itself. Open: is the rug
  really that thick, or is it the sensor's error near 1 m? Asked Jesse.
  Jesse: the rug is about 7 mm. Driver gives no signal strength (x,y,z,rgb
  only), so that can't be checked. Moved 25 cm closer (edge at ~0.58 m):
  the edge itself now reads 0.6-1.6 cm (about right), but the rug surface
  behind it reads as a ramp, rising steadily 2.5 cm at 0.70 m to 5.3 cm at
  1.10 m (about 3.4 degrees), all marked. The wood before it reads flat.
  So the depth sensor reads the dark rug as sloping up: a surface-dependent
  error of the time-of-flight sensor, not our maths (the wood fits within
  mm). The filter fits one floor plane (to the nearest floor) and allows
  only 1 degree per metre beyond it, so the rug becomes a wall. Earlier
  hallway "slope" false obstacles on the runner likely the same thing.
  Idea (our filter): mark steps, not slopes. TRIED, standing still, in a
  test copy only (~/omnibot_tuning/dff_new, compare_steps.py): worse, 25,610
  marked points against 16,994. A point-by-point profile (profile.py) shows
  why: on the dark rug every distance reads short, so the rug edge reads
  ~6 cm nearer and 2.5-3 cm high (really 7 mm), a real jump in the data;
  and the wood's mm-level jitter between dense near pixels tripped it.
  Package unchanged. Not pursuing as is.
  Mistake in my tests: both compared single pictures standing still. The
  filter (read in full on Jesse's prompt) keeps a point only if its 2 cm
  room cell (odom frame) was an obstacle in 4 of the last 5 pictures, which
  is meant to drop errors tied to the sensor's pixels as the robot moves;
  standing still those stay in the same cell and pass. Also: Tommy's launch
  already notes the A010 reads floor as rising past ~1 m (why max_range is
  1.0); the rug ramp is that, worse on the dark rug. Next: test while moving.
  Moving test (rugmove.py: 30 cm stock BackUp, then stock DriveOnHeading
  forward, filter output after voting + local costmap lethal cells):
  - Rug edge (fixed in the room): survives voting, moving or still. Filter
    kept 50-300 points, costmap 18-40 lethal cells throughout. This is what
    walls off the lounge doorway at obstacle_height 1 cm.
  - Rug surface (false ramp): filter marks fell to 0 while backing, but
    mostly because it went past the 1 m range, so not a clean voting test.
    The costmap KEPT its 33 lethal rug cells after the filter stopped
    seeing them: depth marks out of range are never cleared.
  - (see also: depth taken out of the global costmap, under Stopped using)
  - The forward drive aborted after 3 cm, "Collision Ahead" (behaviour
    server). Cause not found: 20 samples of the footprint check (sweep.py)
    found nothing. Open.

## Behaviour setup assessment (2026-12-23)

Checked against the running behavior_server (ros2 param get):
- behavior_server_params.yaml uses pre-Jazzy names (recovery_plugins,
  costmap_topic, footprint_topic) and per-behaviour fields (spin.time_allowance,
  backup.backup_dist ...) that don't exist: all silently ignored. The server
  runs Jazzy defaults (spin, backup, drive_on_heading, wait; the local
  costmap topics). What does apply: max/min_rotational_vel, rotational_acc_lim,
  simulate_ahead_time.
- Recovery tree (navigate_spin_only.xml, both modes), for a robot that sees
  only a 90 degree wedge ahead:
  - it clears both costmaps first, then spins, waits, backs up: Spin and
    BackUp then check collisions against costmaps that have forgotten what's
    beside and behind the tray (like the door jamb);
  - every planning failure clears the whole global costmap, wiping the depth
    sensor's memory of low obstacles; for "Start occupied" it doesn't help
    (SLAM's walls come straight back);
  - 6 retries of the whole cycle: about a minute of recoveries per goal.
- Progress checker (0.3 m in 15 s) is fine: a 180 degree turn at 0.4 rad/s
  takes 8 s.

## Open

- Why the tray ended up against the bedroom door (failure log, last entry, c).
- Door lips: cross square-on, later.
- False depth obstacles near 1 m and rug edges in the hallway.
- README and package.xml (nav2_smac_planner, python3-scipy) before committing.
- 2026-12-23 After the change (restarted from the saved map at Tommy's
  pose), the planner still found NO PATH from the lounge entry into the
  lounge. Not the depth sensor now: the SLAM map has a wall line through
  Tommy's position and occupied specks ahead that the live lidar doesn't
  see, and the live scan drawn over the map is off (the coffee table's
  outline shifted and turned), so Tommy is mislocalised here, or the map
  from the run is warped here. Open.
  Cause found (Claude's mistake): the full run ended at (-0.92, -4.04), then
  Jesse put Tommy on the hall runner for the depth test and SLAM was never
  told. It drew later scans in the wrong place, and that map was saved over
  house_map at 19:16. So "no path into the lounge" was tested on a damaged
  map and says nothing about the depth change, which is still unproven.
  The SLAM distances in the crossing test are unreliable too.
  Spin test: 45 degrees left worked, the next two turns stopped with
  "Collision Ahead" (cause not checked); scan fit fell from 80% to 31%.
  The full run's pose graph is lost. Its picture is kept as
  house_map_full_run.pgm/.yaml (can be viewed or used for navigation, but
  mapping can't continue from it).
- 2026-12-23 Fresh-map run (house_map_2, 10 min limit, depth in the local
  costmap only): Tommy slipped on the carpet edge again while climbing it.
  Jesse nudged him carefully and he carried on. Second time seen, so slip
  detection and a recovery are needed (not built yet).
  Slip was on the lounge rug edge (Jesse). He tried to climb it, so depth
  marks don't always block that edge.
  Result: FAIL. About 2 minutes of exploring, then stuck within ~30 cm of
  (0.45, -0.4) until every frontier was given up (~7 minutes in all, "no
  frontiers left" is misleading). 19 goals sent, 5 mapped on the way, 14
  "navigator couldn't get there". 84 "collision ahead" stops, 12 of 16
  spins refused, all 16 backups fine. The map house_map_2 is smeared (walls
  repeated at different angles): not usable. Cause of the smear not checked.
  Boxed in by what (nearfront.py, standing at the end of the run): 1-2
  lethal cells 0.35-0.40 m ahead, ~10 cm right of centre, in all 8 samples.
  Depth only: 149 of 154 pictures show a patch 0.25-0.40 m ahead, median
  1.3-2.0 cm high; the lidar sees nothing nearer than 0.63 m. Similar low
  patch at 0.20-0.33 m in earlier tests at other spots, so probably an error
  that travels with Tommy (or part of him in view), not a floor object.
  Asked Jesse to look. Not shown that it caused all 84 stops.
  Side effect of taking depth out of the global costmap: the planner can't
  see what the depth sensor blocks, so it can keep sending him at it.
- 2026-12-23 Depth obstacle_height 1 cm -> 2 cm (Jesse's decision), live and
  in bringup_launch.py. Same spot, Tommy not moved: the patch in front of
  the tray went from 149 of 154 pictures to 0 of 144, and the blocking cells
  from 8 of 8 samples to 0 of 8. Things under 2 cm are no longer avoided.
  Not yet tested while driving. Whether the patch was real or false is
  still unknown.
- 2026-12-23 3-minute run at 2 cm (house_map_3): 0 "collision ahead" stops
  from the path follower (84 in ~7 minutes before). Ended after ~80 s with
  "no valid path" everywhere. Cause: turning in a side room, SLAM shifted
  ~50 cm and 12 degrees while gyro and wheels agreed and nothing in the room
  moved, so the doorway was drawn twice and closed.
  Replayed the recording (slamreplay.py: stock slam_toolbox on a private
  ROS domain, no driving). Largest false shift: stock search 103 cm / 23
  deg, all matching settings stock 89 / 22, ours 50 / 11, smaller search
  59 / 14, medium penalties 21 / 5, strong penalties 18 / 2, no matching 0
  (best map, but would never correct a slip). Chose strong. A fake 10 cm
  slip still gave a clean map; bigger slips not tested. One recording only.
  Recording kept in ~/omnibot_tuning/bags/run3.
  Known weakness: the explorer drops a frontier for good after one failed
  plan, so a passing problem can end the run early.
- 2026-12-23 house_map_4: Tommy never moved, motor battery asleep (Jesse
  woke it). Pico, odometry and commands all looked normal, so nothing
  noticed. To add: told to drive but wheels not turning -> stop and say so.
- 2026-12-23 house_map_5: quit at once, nose to a wall, planner refused all
  goals. From the same spot minutes later it planned to all 4. Explorer
  changed: a goal with no way there is only passed over, not blacklisted; if
  there's none at all, back up 15 cm and look again (twice) before stopping,
  and say the map isn't finished. Not needed yet in a run.
- 2026-12-23 house_map_6 (5 min, strong wheel/gyro trust, 2 cm depth, retry
  fix): BEST SO FAR. Used all 5 minutes, 11.3 m driven. 12 goals: 9 mapped on
  the way, 2 no progress for 30 s, 1 not reached. 6 "collision ahead" stops
  (5 at the start, nose to the wall). No sudden SLAM jump; walls mostly
  single and rooms recognisable. Not complete.
  Open: lines drawn across the hallway in the map look like false walls and
  may be why the hall goal failed. Guess, not checked: the lidar hits the
  floor or low things when Tommy tips. Wheels and gyro differed by 83 degrees
  over the run (the fused heading follows the gyro). Recording: bags/run6.
- 2026-12-23 house_map_7 (continued from house_map_6, same settings): BEST.
  About 7 minutes, 21.5 m driven, hall and the rooms off it. 15 goals: 12
  mapped on the way, 2 not reached, 1 no progress. No large SLAM jump;
  biggest single correction about 4 degrees. 14 "collision ahead" stops.
  The lines across the hallway cleared by themselves, as Jesse expected.
  The back-up-and-look-again step ran: once when he didn't fit where he
  stood (worked, carried on), then twice at the end without finding a way.
  Stopped honestly with 6 small frontiers left: no room or no route.
  Candidate for the house map. Recording: bags/run7.

## Right side of the bed (2026-12-23)

Goal: reach the far (right) side of the bed, which house_map_7 left out. The way
in is right along the foot of the bed (62 cm by tape), then left (68 cm).

- **Failed: stopped at the bedroom doorway.** Stray lidar marks in the global
  costmap blocked every route; Nav2's clear service fixed that. The explorer now
  clears them before backing up when it can't plan (step tested alone, not yet in
  a full run). Then collision stops at the door frame, with false depth points
  trailing behind its edge. Added `trail_deg` to depth_floor_filter (15 here; see
  its README). He then got through. Not proven that the rule alone did it.
- **Failed: sent up the wrong side.** Claude misread the map; the "wall" there was
  the open door. Check which way is which with the user before picking goals.
- **Failed: no route along the foot of the bed on house_map_7.** Its gap is 45-50 cm
  there: bed edge about 10 cm out and the wall drawn twice, probably from small
  position errors. Not inflation. Redrawing with a higher `occupancy_threshold`
  didn't move the bed edge.
- **Changed: `occupancy_threshold` 0.1 -> 0.2** so wrong marks clear sooner. At 0.3
  walls got holes. On a new map started in the gap it measured 55-60 cm.
- **Dropped: the quarter-turn recovery** in `navigate_spin_only.xml`. In a narrow
  gap it left him sideways with no route out, twice.
- **Tried and dropped: a second 15 cm back-up in its place.** Turning round at the
  head end, he'd started too close to the wall, so Nav2 stopped the turn and backed
  him up twice, against the bed. The lidar can't see behind him and that part of the
  bed wasn't on the map. His map position ended about 10 cm out, probably from wheel
  slip. One back-up is left, which can still go wrong the same way.
- **Failed: goal too close to the corner**, where a lamp and cables stand.
- **Worked:** Nav2 drove him from the foot of the bed round the corner to the right
  side with no collision stops.
- **Failed: getting back out by Nav2 alone.** It needed three small hand-sent moves
  (stock DriveOnHeading and Spin) to turn round at the head end. Nav2 then drove him
  back round the corner, but he ended 13 cm wide of the planned line (y -0.20, not
  -0.07) against the wall at the foot of the bed: "Start occupied". Later the live lidar
  showed about 10 cm clear each side, so at least part of that was his map position
  being out (it had slipped at the bed), not steering.

Open: Spin was refused three times ("Collision Ahead"). For the one checked, the
costmap a few seconds later showed nothing in the way.

## Bedroom to kitchen (2026-12-23)

- **Worked:** Nav2 drove him out of the bedroom, down the hall and into the kitchen,
  on fresh maps started where he stood. No collision stops on those legs.
- **Failed: house_map_7 for the hall.** Part of the left wall is drawn twice, about
  20 cm apart. Continuing the map, SLAM locked onto the wrong copy (17 cm out). With
  AMCL on the saved map his position was good, but the false wall plus an object by
  the right wall left about 40 cm, so no route. The live gap was about 65 cm.
  Don't continue house_map_7; make a fresh full map.
- **Failed: AMCL started at its default position** for a few seconds, which left false
  lidar marks in the kitchen. Clear the global costmap after setting the position.
- **Failed: motor battery asleep.** Told to drive for over 2 minutes, wheels barely
  turned, nothing noticed. Still to do: stop and say so.
- **Depth sensor against lidar, facing a flat wall:** how far out it is depends on
  the wall, so no single scale or offset fixes it. With the lens at the taped 19.5 cm
  and no scaling, 12-18 cm up:

  | Distance (lidar) | Hall wall | Kitchen wall (worked back from a 0.96 scale) |
  |---|---|---|
  | 53 cm | +1.9 cm | +0.3 cm |
  | 73 cm | +2.7 cm | -0.1 cm |
  | 92-94 cm | +3.5 cm | -1.2 cm |

  A 0.96 scale was set from the hall wall alone; on the kitchen wall it read 1.6 to
  4.7 cm too close. Measure on more than one surface before correcting. The turn
  did show on both walls: about 3 degrees.

## house_map_8 (2026-12-23)

- **First run (from blank, started in the kitchen):** 8 minutes, 14.9 m, thin single
  walls, but no bedroom and only part of the far room. Stopped with 4 frontiers left.
- **Failed: planning time limit of 2 s** (our setting, Nav2's default is 5). Routes into
  the hall take about 4 s, so they came back as "no valid path". Now 5 s.
- **Failed: one failure crossed a place off for good.** Now it gets a second go after
  everything else.
- **Failed: rooms counted as done when glimpsed from across the room.** Jesse's rule:
  every wall must be seen from within 1.5 m (`--near`). Tested on this run's
  recording: it picks the far room, the room ends and the lounge walls.
- **Worked: slipping check** (`tools/motion_check.py`). A real slip leaving the kitchen:
  wheels 18 cm, lidar nothing. Backed off, turned, got past. A second alarm at the
  bathroom door was a partial slip (wheels 71 degrees, gyro 17).
- **Stray mark in the narrow opening (house_map_9 run):** he gave up on the ~60 cm opening
  near (-2.95, 1.5). The planner's map had a blob in the middle of it that the SLAM map
  didn't; in the house_map_8 recording the lidar saw through that spot thousands of times
  and never hit it. Clearing the global costmap removed it. (A 4 to 9 cm
  improvement was first noted here: wrong, the two plans had different starts.) The explorer now clears it after every failed goal (not yet run).
  What made the mark, and whether it alone caused the collision stops, isn't known.
- **house_map_9 stopped by hand, wedged by the bin.** Two causes:
  - The hall's left wall is drawn twice: y 2.09 on the first pass (house_map_8 run),
    1.82-1.89 on every pass after the bathroom. No single jump: many corrections of
    3-6 cm. The false copy leaves ~40 cm of hall, so the planner calls the hall shut
    and plans 12 m to a goal 2.6 m away, by way of the gap beside the bin.
  - The bin's foot pedal sticks out below the lidar. Only the local costmap has the depth
    sensor, so the planner keeps routing past the pedal and the controller keeps stopping.
- **Tried: planner cost_penalty 2 / 5 / 10** to keep to the middle. The gap's tightest point
  stays 8 / 8 / 9 cm, and 10 loses a route. Not changed: it isn't the problem.
- Don't carry on from house_map_8 or 9: the false hall wall is in both.

## Rule: the saved map comes from the lidar only

- slam_toolbox builds it from `/scan` and nothing else (`scan_topic` in
  `config/slam_toolbox_mapping_config.yaml`). Never give it the depth sensor.
- From 2026-12-23 the depth sensor is also in the **planner's** costmap while mapping
  (`config/global_costmap_mapping.yaml`), so he plans round low things such as the bin's
  pedal. That costmap is never saved and never goes back into SLAM.
- This replaces "depth in the local costmap only" for mapping mode. It was local only
  because false marks used to shut doorways; now the filter drops points behind edges and
  the explorer clears the planner's marks after a failed goal.
- **Check before each remap:** `ros2 node info /slam_toolbox` must list `/scan` as its
  only sensor subscription.

- **Tested on the gap beside the bin**, by Nav2, on a blank map: in, arrived (two stops,
  one back-up); out, through the gap but over the 45 s limit with four stops; in again,
  arrived with no stops. Getting out is still the weak spot. In the last check 13 of 17
  spots only the depth sensor saw were blocked in the planner's costmap.

## The double hall wall (2026-12-23)

- Replayed the house_map_8 recording through slam_toolbox with one thing changed at a
  time. Tonight's settings gave the same double wall as the real run, so it's a fair test.
- **Fixed by `scan_buffer_size` 50** (was 20): wall drawn once at 30, 40, 50, 60 and 80.
  On the older run7 recording it also removes a smeared room; on run10 (no big doubling)
  a couple of walls come out slightly thicker with 50. Not yet proven on a live run.
- **No help:** loop closing made easier (identical map), closer scan links, finer steps.
- **Worse:** stock distance/angle penalties (walls bent, jumps up to 52 cm). Keep ours.
- How to repeat it: replay the bag's `/scan`, `/tf` and `/tf_static` (without the old
  map -> odom) into slam_toolbox on a private ROS domain, never the robot's own.

## house_map_10 (2026-12-23)

- **First try at house_map_9 stopped at once: motor battery asleep.** Told to turn for
  3.4 s, wheels and gyro at zero. The stuck check caught it; the next try worked.
- **Started** from blank beside the bin with all of the above: 1.5 m rule, second tries,
  slip check, 5 s planning, depth in the planner's costmap, 50-scan buffer. Result below.
- **Result:** 13 minutes, 37 m2, much further than before, one slip handled. Stopped with
  27 places left, "no way to any frontier". Don't use the map: its lower part is bent.
- **Failed: SLAM overruled a good gyro.** While turning, wheels said 80 degrees and gyro 74,
  SLAM 6. Wheels and gyro alone draw the flat square, with 10-20 cm of drift.
- **Fixed in replay by a shorter leash** on lidar matching (0.5 m across, 3 degrees, no
  response expansion). Biggest jump 82 -> 16 cm; hall drawn once and rooms square on all
  four recordings (run7, 8, 10, 11). 0.3 m did as well; 0.5 leaves room for a wheel slip.
- **No help on that recording:** buffer 20/30/80, stricter angle penalty, no loop closing,
  or a smaller angle alone.
- **Seen:** crossing a door lip tips him about 12 degrees and the lidar then hits the
  floor, drawing arcs across the hall. Not dealt with yet.
- **Seen: stop-start driving.** Nav2 plans again twice a second and he stops whenever that
  fails. Idea, not tried: keep the current route unless it's blocked.

## house_map_11 and 12 (2026-12-23)

- **Worked: the short leash on lidar matching, live.** house_map_11 (18 minutes) has a
  straight hall and square rooms, with no bent part. 12 carries on from it.
- **Not finished: the bedroom's long narrow sections aren't mapped.** 12 stopped after
  about 5 minutes, inside the doorway, with 16 places left and no route to any.
- **Failed: getting through the bedroom door alone.** The open door leaves 45-50 cm for his
  34.5. He arrives a few cm or degrees off and the collision check stops him. It took
  five sets of small moves to line him up at about 120 degrees; then Nav2 drove him in.
- **Failed: goals at the middle of a frontier.** In tight rooms that's often a spot he
  barely fits; each one with no route costs the full 5 s. Picking the spot and heading
  with the most room round his outline gave routes in 0.1 s to the same room.
- **Next:** pick goals that way in the explorer, and line up square with a narrow doorway
  before driving through it.

## Bedroom door by himself (2026-12-23, late)

- **Result:** `--goto` trips with no hand-stepping: in once, out twice, but slow (2-3
  minutes) and only after several failed tries and fixes. Not reliable yet.
- **Added: `moves()` in `tools/tight_fit.py`.** When Nav2's planner has no way, or a tight
  one, it searches for a way using turns on the spot, straight drives and backing up.
- **Stopped using: the straight-line gap code** (`gap_line`, `line_up`, `approach`,
  `way_out`). It got him through the door, but there's a second squeeze just inside,
  between the open door and what's on his left, and the way bends there.
- **Slimmer:** routes may pass 2.5 cm from the middle of a marked cell (was 3.5), and
  `footprint_padding` is 0 in both costmaps (Nav2 adds 1 cm otherwise).
- **Failed: wiping the local costmap before each move.** It also removed the walls beside
  him, so Nav2 let him turn until the map had his corner over the door post. Removed.
- **Failed: trusting old local marks.** They slide up to 20 cm from the map while he looks
  away and half shut the door. Now used only within 45 cm, or 90 cm ahead of him.
- **Nav2 refuses some clear moves.** It draws his outline on whole 5 cm cells, so it can
  clip one he'd miss (seen by repeating its check). He used to ask again ten times.
- **Wrong guess: Nav2's copy of the map being out of date.** `always_send_full_costmap`
  was tried for it and put back to false.
- **Recovery is now backing up:** 10, 20, 30, then 40 cm, when a move is refused, a turn is
  stopped or there's no way on. The version driven only did 10 cm after a refusal.
- **Socks on the floor** stopped the last try going in. Real, 3-5 cm tall, seen by the
  depth sensor: he was right to stop.
- **Added, not tried on him:** the longer back-ups, and reversing over an edge he slips on
  (back 15 cm, turn right round, reverse over it; the old wiggle if there's no room).
- **Tests:** 17 route tests pass on the Pi. `test_recovery.py` has never finished there: it
  ran out of time at 80 s. The flake8 and pep257 style checks fail.
- **house_map_13** is 12 plus these trips. Not looked at yet, so 12 is still the base map.
- **Next:** pick up the socks, finish `test_recovery.py`, then door trips in and out until
  they're reliable. Only then carry on mapping, under a new name.
- **Idea, not tried:** 2.5 cm cells in the local costmap, to halve Nav2's rounding. Check
  first that the depth sensor still clears its old marks at that size.
