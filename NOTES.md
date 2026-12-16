# Notes

What was built, the decisions taken along the way, the behaviour test results, what is
still weak, and what I would tune next.

## What is done

- **Workspace** in two crates: `skies_core` (simulation without graphics, testable headless)
  and `skies_game` (macroquad window). The rendering base (GPU wrapper, shadows, post
  processing, dynamic resolution, quality levels) comes from Cozy Rally.
- **Flight physics** (`skies_core`): 6-DOF rigid body, quaternion attitude, fixed 240 Hz step
  with an accumulator and render interpolation. Aerodynamics per surface: four wing panels,
  two stabilators, two canted fins, the fuselage, each with its own aerodynamic centre, lift
  curve (linear to ~17°, soft stall, post-stall decay, symmetric for negative alpha),
  parasitic + induced drag, control-surface deflection changing the panel's lift, downwash
  and wing wake on the tail, a centre-of-pressure shift and buffet with separation. Drag from
  the gear, flaps, airbrake and transonic wave drag. Exponential atmosphere. Afterburning
  engine with spool lag, light-off delay, density lapse and Mach ram effect. Three
  spring-damper gear legs with rolling and side friction, anti-skid brakes, nose-wheel
  steering and a static-friction anchor. Hull points for belly and wingtip contact; hard,
  gear-up or water contact is a crash. Pilot G tolerance: grey-out, G-LOC (several seconds
  with hands off the stick) and red-out.
- **Control:** instructor mode by default. The mouse turns an aim direction, and the
  instructor flies the aircraft there, arcade style: it banks no further than the turn
  needs, pushes over with the wings level for targets below the nose, trims small offsets
  with the rudder, and flies a shaped load factor with feed-forward from the aircraft's own
  quasi-static aerodynamics. It works only through the stick, rudder and nose wheel, so stall
  and energy loss still happen. A fly-by-wire-style alpha/G limiter (9 g, -3 g, 24°) works
  in both modes and can be switched off. Manual mode puts the keyboard or gamepad on the
  surfaces. Holding a stick key in instructor mode takes over that axis.
- **Flight lab and tests:** `examples/flightlab.rs` runs the scenarios headless, printing
  metrics, text plots and CSV. `examples/aimlab.rs` measures the mouse-aim feel (bank,
  wobble, time to the aim, overshoot, G) for aim steps, sweeps, starts from a bank, and
  precision (time to within 0.5°, tracking weaves and ramps; `AIMLAB_TRACE=1` prints a time
  series). `tests/behaviour.rs` checks the brief's behaviour goals plus
  landing, crashes, stall speed, top speed, the limiter, the instructor and the target
  aircraft.
- **Game:** chase camera (follows the aim in instructor mode, lags the aircraft in manual
  mode, positional lag under acceleration, shake at high G, stall buffet, ground roll and
  impacts), cockpit camera, free look; keyboard, mouse and gamepad input; pause, help, reset;
  particle effects without textures (crash fireball and smoke column, tyre smoke, scrape
  dust, wingtip vapour at high G, vapour over the wing at high alpha, a vapour cone around
  Mach 1); a second aircraft
  flying a loop around the valley as a target to chase.
- **HUD** (`hud/`): green glowing vector symbology with its own vector font. Speed and
  altitude tapes, heading tape, conformal pitch ladder (cockpit), flight path marker, alpha,
  G and max G, throttle, AB, engine %, gear, flaps, airbrake, brakes, mode, limiter, bank
  scale, STALL / OVER-G / GEAR / PULL UP warnings, the instructor's aim marker, the target
  box, grey-out / G-LOC / red-out overlays, crash screen, pause, help.
- **Sound** (`audio/`): synthesised in real time (cpal), with no samples. Turbine whine from
  blade-pass and compressor tones following the spool, a three-band roar following thrust,
  afterburner rumble, light-off "whoomp" and crackle, wind rising with dynamic pressure,
  canopy hiss in the cockpit, buffet, stall and over-G tones, G-LOC heartbeat, rolling and
  runway joints, tyre chirp on touchdown, skid, scrape, gear motor and clunks, the sonic
  boom through Mach 1 (a double crack that swamps the engine for a moment), and the crash.
  Doppler and distance from the camera, plus a muffled cockpit mix.
- **World** (`scene/`), procedural terrain: a valley with the airfield (2.8 km runway with
  threshold bars, designators, centre line, touchdown zone and aiming point marks, edge and
  approach lights and PAPI, taxiways, apron, numbered hangars, hardened shelters, radar, tower,
  fire station, fences, windsock, vehicles), hills with field patchwork, hedgerows, forests, villages with roads, a lake,
  mountains with a far ring beyond the grid, and cumulus clouds. Sky, sun, fog and shadows
  as in Cozy Rally.
- **Aircraft model** (`models/`): a procedural F-35A look-alike (see below), with moving
  flaperons, stabilators, rudders, gear with doors, an animated nozzle and an emissive
  afterburner.
- **Planet and space** (`skies_core/src/planet.rs`): the valley sits on a 600 km planet
  (g 9.81 at the surface, low orbit about 2.2 km/s and 35 minutes). Gravity is the exact
  central field; the atmosphere fades to vacuum between 60 and 85 km. The world uses a
  floating origin: a local tangent frame under the player that re-bases every 250 m, so f32
  keeps centimetres anywhere on the planet (`World::rebased` tells the game to move its
  camera, aim and effects along). Away from home the ground is a procedural planet relief
  (continents, mountain ranges, oceans) that blends into the home terrain between 30 and
  55 km. Position and velocity are integrated with compensated (two-sum) f32 sums, so an
  orbit holds its height to a few metres over a whole period.
- **The Shrike interceptor** (`skies_core/src/ship.rs`, `models/ship.rs`): an original light
  VTOL space fighter, 13.5 m, 8 t: a faceted wedge hull with sharp chines, short cranked
  wings ending in thruster pods, outward-canted fins, a plasma drive (150 kN, 260 kN boost,
  no density lapse) and three landing legs. Thrusters give lift (1.9 g up), strafe, retro and
  attitude torque. Flight assist (in the physics step) makes it go where it points: it
  cancels sideways and vertical drift with feed-forward of every other force, holds a hover
  when slow with the throttle closed, and limits the sink near the ground with the legs
  down. `ShipControl` turns the nose to the mouse aim with braking-curve rate commands, banks
  and pulls in the air (with G/alpha protection), and in space lines the wings up with the
  aim frame, which A / D roll (so the chase view rolls with the ship and the mouse always
  moves the nose across the screen).
- **Space flight model ("it should just go where you look"):** above the air the vector
  drive (`ThrusterParams::vector_tau`, 0.22 s) swings the velocity onto the nose, keeping its
  speed. Velocities are taken relative to `Aircraft::ref_orbit`, the circular orbit the ship
  was placed in (`World::place`, i.e. hyperjump arrivals); the assist then also leaves
  gravity to that free-falling frame. So a gate field or a station stays put around a
  stopped ship, and a 90° turn at 150 m/s takes about 1.4 s (test
  `goes_where_it_points_in_space_relative_to_its_orbit`). Before this the arrival left the
  assist off and the ship drifted along its orbit wherever it pointed, and A / D or the
  arrow keys swung the aim back onto the drift (the jet's "stick overrides the aim" rule),
  which read as broken steering. Without a reference orbit (a climb from home) speeds are
  relative to the planet.
- **Curved rendering:** the scenery is still modelled flat around home and bent onto the
  sphere in the vertex shader; the whole planet is a cube-sphere mesh coloured from the same
  relief as the physics, drawn first with its own deep depth range. The sky fades to black
  with altitude, with stars (fixed to the planet frame), a limb glow and a sun glare. HUD:
  assist state, SPACE / ATMO %, apoapsis / periapsis, orbital period, true speed in thin
  air (relative to the reference orbit in space) and the altitude in km above 20 km.
- **Runway decals:** the paved surfaces and paint lie on ground that is exactly as flat as
  they are, so they relied on polygon offset alone, which drivers implement differently
  (reported as the runway clipping into the ground). They are now also pulled towards the
  eye along the view ray in the vertex shader (`DrawParams::pull`, 0.2–0.3 % of the
  distance): the same pixels, always in front of the ground at any distance.

- **Universe and travel:** `skies_core::universe` generates a seeded catalogue: 4 galaxies,
  7–9 star systems each, 2–4 worlds per system (home: EMBERHOLD with MEADOWMERE, the home
  planet, an ice and a desert world), gas giants, moons, rings, nebulae, black holes, and 1–3
  points of interest per world on circular orbits (asteroid fields with a gate loop, derelict
  stations, beacons). Only one planet is simulated at a time: every world has the home
  planet's radius and gravity and its own `Relief` (seeded continents and ranges) and colour
  palette (`PlanetLook`). Distances inside a system are compressed (a system unit is 20 000
  km), so neighbours show as discs and crescents in the sky. The star map (`hud/map.rs`) sets
  a course; the nav overlay (`hud/nav.rs`) shows the marker, the jump prompt, the next gate
  and the toasts; `space/activity.rs` runs the jump, the discoveries and the activities.
  Backdrop bodies are drawn in their own depth pass at a compressed distance
  (`d' = 500 km * (d / 500 km)^0.4`, scaled by d'/d so they keep their apparent size), between
  the sky and the planet; each is lit from its own direction to the star, so neighbours show
  phases. Lighting in space follows the planet's shadow (no more night far from the planet).
- **Surfaces of other worlds:** below 90 km over any world but home, a detailed ground patch
  (`scene/surface.rs`) is drawn over the planet mesh (after a depth clear). It sits on the
  cube-sphere lattice of the world, so it holds still as you fly: three nested levels with
  30 m, 120 m and 480 m cells (about 1.4, 5.8 and 23 km half-width), the finer level cut out
  of the coarser one and its rim stitched onto the coarser edges (no cracks), plus a skirt.
  A worker thread rebuilds it (about 50 ms) when the eye has moved a few cells, and the old
  patch stays on screen until the new one is ready. Props are scattered on a lattice fixed to
  the planet, each cell with its own seed, so they don't move either: trees and boulders on
  verdant and ocean worlds, hoodoos and shrubs in deserts, ice spires, basalt columns and
  glowing vents on lava worlds, mushrooms and glowing crystals on toxic worlds; none in the
  water or on steep slopes. The ground under it comes from `skies_core::planet::relief_detail`
  (hills, rough ground, dune fields, mesa terraces, tuned per kind of world), which the
  physics uses too, so what you see is what you land on. The planet mesh keeps using the
  coarse relief (`relief_at_coarse`), so it stays smooth from orbit. It fades in between 90
  and 65 km (drawn blended until then), and the outer 14 cells of its coarsest level (about
  7 km) are a separate blended mesh whose vertex alpha falls to 0 at the edge, so it melts
  into the planet mesh instead of ending at a line.
- **Clouds on other worlds:** one cloud-cover function (`scene::planet::cloud_density`, 3-D
  value noise on the unit sphere, about 70 km cells) is used twice: in the planet shader as
  a cloud layer seen from above (with finer noise breaking it into cells, visible from 9 km
  up, fully from 22 km), and on the CPU for cumulus near the ground (`scene/world_clouds.rs`):
  2.6 km lattice cells fixed to the planet, each with its own seed, get a cloud with the
  chance the cover gives, built from the same puffs as the home clouds and bent onto the
  sphere from an anchor near the camera (rebuilt, about 2 ms, after 9 km of travel; built
  out to 30 km so nothing pops inside the 19 km fade). Colours, cover and cloud base are per
  kind of world (`PlanetLook`). Home keeps its valley cumulus and gets the layer from orbit.
- **Entry brake:** coming down from orbit the craft can arrive at 2.5 km/s in air too thin to
  slow it, and the retro thrusters (then 1.2 g) needed 150 km to stop it. With the assist on
  and below 85 km, the speed through the air now bleeds off towards a safe speed for the
  height (550 m/s + 0.045 per metre: 1450 m/s at 20 km, 2350 m/s at 40 km), at most 5 g,
  fading in from the edge of space (`ThrusterParams::entry_*`). It works on the velocity
  directly (like the vector drive), not as a force, so it doesn't load the pilot. The retro
  thrusters went to 2.5 g. A dive at 40 degrees, boosting until 40 km, is down to 1000 m/s at
  10 km, and B held from 3 km above the ground stops it about 1 km up (tested).

## How it was made

I wrote the core, the flight model, the control laws, the tests and the integration, and
acted as quality control. Four subagents built the parts that can be judged by eye or ear,
each in its own git worktree and branch, which I reviewed from screenshots and spectrograms
before merging:
the F-35 model, the scenery and airfield detail, the HUD and the sound. Work I found
not good enough went back for another round: the HUD's chase-view clutter, labels cut at the
tape edges, and the help text; the F-35's first pass, which had a slim generic fuselage instead of
the F-35's wide blended body and no gear, and its second, whose side profile was still too
thin (no dorsal hump behind the canopy, flat intake cheeks, a needle nose). Several agents were interrupted by the API usage
limit and were resumed after the reset.

## Decisions

- **The aircraft is F-35A class rather than "a 12 t fighter":** the user asked for an
  F-35 that looks nearly 1:1, so the physics geometry follows the real airframe (15.7 m
  long, 10.7 m span, 42.7 m² wing, twin canted fins, all-moving stabilators). The mass is
  set to 14 t (about empty plus a light fuel load) instead of a typical 20 t+ takeoff weight,
  so that the brief's numbers still hold: T/W 1.11 with afterburner, liftoff 280–300 km/h,
  clean stall about 220 km/h, about 1300 km/h at sea level.
- **Takeoff distance is measured from brake release to 15 m height** (the usual "takeoff
  distance" definition, 50 ft screen height): 576 m with the afterburner, 766 m without. The
  ground roll itself is shorter (about 330 m with the afterburner, 500 m dry). That is
  physically consistent with T/W 1.1, and pretending otherwise would have needed fake drag.
- **Instructor = acceleration command with model feed-forward.** A plain PID on the nose
  angle either oscillated or was sluggish over the speed range. Commanding a turn rate of
  the flight path towards the aim, flying the lift vector (roll, then load factor), and
  feeding forward the stick that trims the needed alpha (tabulated from the aircraft's own
  quasi-static aerodynamics per flap setting) gives a crisp, non-oscillating response from
  250 to 1300 km/h. It aims the flight path, not the nose, so the aircraft goes where the
  marker is.
- **Arcade mouse aim, War Thunder style** (rewritten after "it flips when I aim down, the
  flight is unstable"). The first instructor always rolled the lift vector straight at the
  aim: any dive meant a half roll and a pull inverted, 10° to the side banked 120°, and 3°
  to the side rocked the wings. Now:
  - **Bank** is the path-frame direction of the lift the turn needs (turn rate towards the
    aim plus holding the weight), capped at 135° and at 7× the sideways angle, so small
    offsets need little bank. The turn is sized to the lift the jet can actually make (G
    limit, alpha limit at this speed), so a hard "level" turn banks to where the lift still
    holds the weight and doesn't sink.
  - **Push or pull, by the roll already flown:** of pulling (lift at the turn, up to 9 g)
    and pushing (lift away from it), the instructor takes the one that needs the least
    rolling from the current bank, pulling unless pushing saves over 100° of roll, and
    pushing only from within 90° of wings level. So from level flight a target below is
    reached by pushing over with the wings level, down to -2.2 g (red-out starts at -3);
    but once the player has rolled (A/D) or is upside down, the turn goes through that
    roll and pulls, a split-S when inverted, and the jet rolls upright once on the aim.
    The first version pushed for any target below whatever the bank, and rolled a banked
    jet back upright first (asked for: "when I roll and point down it should do the most
    optimal turn in the current roll"). Hysteresis keeps it from dithering; sideways
    components bank the other way when pushing, as negative lift needs.
  - **Small corrections fly like an autopilot** (asked for: "precise steering and
    manoeuvres are hard"). Below about 12° off the aim (fully by 24°) the sideways error
    sets a bank (lateral acceleration against gravity, at most 12° of bank per degree off)
    and the vertical error the load, and the load the bank needs is fed forward. Before,
    everything went through the lift direction, whose bank for small offsets had to be
    capped hard to stop rocking, so a 2° correction took 3.5 s. Upside down with the target
    below it does the same about the inverted attitude while it pulls, and rolls upright
    once on the aim (flying on inverted would need negative G, which reverses the steering).
  - **The aim's motion is fed forward:** the instructor estimates how fast the mouse moves
    the aim (filtered, 0.08 s; jumps ignored; at most 0.5 rad/s) and turns the path with
    it, so a moving aim is led instead of chased (5°/s: 7° behind before, about 3° now;
    vertically 4.4° → 0.8°). While the stick overrides an axis the aim follows the flight
    path, so the estimate is dropped then (it would feed the aircraft's own turn back).
  - **Rudder** yaws small sideways offsets (under ~8°) out as well.
  - **Turns chain** (asked for: "sudden turns don't chain together, I want to switch
    directions quickly"). Measured with flick-then-flick scenarios in `aimlab`, a reversal
    (hard right, then hard left mid-turn) took 1.25 s to start turning the new way and
    often pushed -3.4 g: banked right, with the aim now on the left, rolling back to push
    on negative lift needed less roll than rolling over to pull. Fixes: push mode only for
    a target below (the lift the turn wants points down); the G command never asks past
    what the jet can pull now (it used to ask 9.8 g against the limiter's 5.7, so the
    unload waited for the command to come down, and the integrator wound up into a
    negative-G dip); the instructor's roll uses the fly-by-wire roll feed-forward, with
    anticipation of the roll still to come so a quick bank stops where it should; the pull
    fades in with how far the lift already points the right way (a cosine, instead of
    waiting until the roll is nearly done), and G builds at 10 g/s (12 g/s back towards 1 g);
    the flaperon and stabilator actuators are quicker (200°/s and 120°/s, were 80 and 60:
    a full aileron reversal took half a second before the roll even started) and the roll
    authority higher (flaperon 0.16 → 0.22, differential stabilator 5° → 7°), as roll is
    slow while pulling G. Now a reversal at 650 km/h bites in 1.0 s with no negative-G
    push (0.7 s at 1000 km/h); at 450 km/h and 4000 m the jet can only pull about 3 g,
    so turns there stay slow.
  - **Pitch** commands the path rate from the angle between aim and flight path in the
    body's pitch plane, with anticipation of the path's turn rate (0.4 s) and the alpha rate
    (0.15 s). Commanding from the nose porpoised (the nose arrives before the path), and
    without anticipation 3° up swung from -1.3 to +3.8 g.
  - **Roll, then pull:** while the wings are still far from the bank they're rolling to, the
    pitch command fades to the 1 g line, so a diagonal aim doesn't push and then pull 8 g.
  - **G onset shaping:** the load command moves at most 6 g/s (3 g/s for pushes) away from
    1 g and 20 g/s back. A step command overshot the short period by a third; a slow
    release let a vertical pull sail past the aim.
  - **The pitch integrator leaks** (time constant 2 s): a bias wound in while the 9 g
    limiter held the stick otherwise pushed -3.5 g in the next manoeuvre at 1000 km/h.
  - **Low-speed protection:** the steepest climb the aim may ask for drops from 90° at
    450 km/h to -5° at 230 km/h, so pulling the mouse up at low speed trades into a
    sustainable climb instead of a stall.
  - **AI traffic** uses the same instructor capped at 4 g.
- **The limiter is a fly-by-wire-style stick limit** from the same static model: the stick
  that would trim the aircraft at the alpha where the load factor reaches 9 g (or 24°
  alpha) at the current dynamic pressure, minus a lead on the alpha rate, plus a slow
  integrator on the remaining alpha/G margin for what the static model misses (pitch-rate
  damping in a sustained turn). An earlier proportional limiter on measured alpha and G
  wound up or limit-cycled in hard turns.
- **The limiter applies in manual mode too** (switchable with L), as on a fly-by-wire jet.
- **Roll is a fly-by-wire rate command** when the stick or A/D keys fly roll: full stick asks
  for 200°/s, and a feed-forward from the airframe's roll response (about 1.6°/s per m/s of
  airspeed at full deflection) plus a proportional term delivers it. The raw surfaces roll
  about 130°/s at 300 km/h but over 450°/s at 1200 km/h, which made keyboard roll sluggish
  when slow and twitchy when fast. A centred stick now holds the bank. Below flying speed, on the ground
  and with L off it is direct.
- **Mouse aim like a modern flight game:** the mouse turns a world-fixed aim direction and
  the chase camera looks along it (instead of a cursor on the screen, which would turn
  forever as the camera follows). The aim frame levels itself to the horizon except near the
  vertical, so loops go over the top. While the stick overrides the instructor, or in manual
  mode, the aim follows the flight path so that releasing the stick holds the current path.
- **The instructor runs at the physics rate** (`World::update_with` asks for controls before
  every 240 Hz step), exactly as in the flight lab, so lab results carry over to the game.
- **Parking brake on the threshold** until the first throttle or brake input, so the
  aircraft really starts stopped (idle thrust is enough to creep).
- **Positions in f32:** the world is about ±20 km, where f32 still resolves centimetres.
  Render interpolation and the camera use the same numbers.
- **Gamepad support on Linux is an opt-in cargo feature** because gilrs needs libudev
  headers (as in Cozy Rally).

- **Floating origin rather than f64 everywhere.** Everything that existed (physics, gear,
  camera, effects, shaders) is Y-up f32 around the origin. A tangent frame that follows the
  player keeps all of it valid; only gravity, "up", altitude and the ground lookup became
  planet-aware (`Ground` replaces `&Terrain` in the physics). The frame rotation itself is
  f64, as are the orbit elements.
- **The planet doesn't rotate** and the sun is fixed in the planet frame, so the home valley
  keeps its afternoon light. Heading on the HUD is relative to the local frame, which drifts
  slowly from true north on long trips.
- **Flight assist means "fly where it points".** It cancels gravity across the nose too, so
  with the assist on, a ship pointed at the horizon in orbit flies straight off along it. A
  ballistic coast (climbing to apoapsis, cruising in orbit) needs the assist off (F). This
  keeps the controls simple in the air (point and go), and makes switching the assist off a
  deliberate "space mode" with real orbital mechanics.
- **Scenery vs planet:** the detailed home scenery is drawn over the planet (after a depth
  clear) while the eye is under 30 km and near home; the clouds under 15 km. Above that only
  the planet mesh is drawn (about 4.7 km per vertex).

## Behaviour test results

`cargo test --release --workspace`: all pass. The behaviour goals from the brief, with the
values the flight lab measures (`flightlab all`):

| Goal | Result |
|---|---|
| Full power: takes off at a sensible speed after ~600–1000 m, longer without afterburner | Liftoff 301 km/h, 15 m height after 576 m (AB); 282 km/h, 766 m (dry) |
| Trimmed level flight stable for a minute, no rotational drift | 60 s hands off: max rate 0.00°/s, altitude deviation 0.0 m, heading drift 0.0° |
| Hard turn at high G loses speed | 750 km/h turn with the limiter: 40 % speed lost, alpha held at 20.0°; at 950 km/h the limiter holds 8–9.6 g, and without it the pull exceeds 9.8 g |
| Too slow with the stick back: stall, nose drop, recoverable | Stalls at 234 km/h, alpha to 30°, nose drops 9.7° with the wings level, recovered in 12.6 s losing 305 m |
| Released controls don't oscillate more and more | Pitch, roll and yaw doublets decay to 0.00, 0.02 and 0.03 of the first peak |
| Standing on the runway with brakes: no creep, bounce or jitter | 20 s at idle: 0.00 cm drift, 0.06 mm height range, 0.04°/s max rate; holds 70 % throttle |

Other checks:

- 1 g stall speed: 216 km/h clean (static polar 219), 211 km/h in landing configuration.
- Top speed at 300 m with full afterburner: 1295 km/h, Mach 1.08.
- Roll rate at 600 km/h (raw surfaces, limiter off): 263°/s.
- Landing: an approach at 285 km/h touches down at 271 km/h with 1.4 m/s sink, 490 m past
  the threshold, and stops in 850 m.
- A 2 m/s touchdown is fine; at 6 m/s, or with the gear up, it is a crash.
- The target aircraft flies its circuit for 4 minutes: every waypoint, never below 120 m
  above the ground, under 6 g.
- In the game, `SKIES_AUTO=land` flies the approach spawn through the normal instructor
  path: touchdown on the centre line at about 260 km/h, then braking to a stop.
- Fly-by-wire roll at full stick: 174°/s at 450 km/h (all the airframe has), 206°/s at
  650 km/h, 209°/s at 1100 km/h; with the stick centred the bank drifts under 2.5° in 2 s.
- The instructor reaches an aim 90° to the side and 10° up within 20 s, holding it within
  3° with the wings level; stick input takes over the pitch axis.
- Mouse aim (`aimlab`, 650 km/h, 4000 m): 3° right banks 17° with no wobble and the path is
  on the aim in 1.5 s; 3° up in 0.8 s at 0.9 to 1.8 g with wings level; 10°, 30° and 60°
  down with the wings level (0° bank) at -1.6 to -2.4 g, on the aim in 1.9, 4.0 and 8.1 s;
  90° right banks 82° at 5.7 g and is there in 7.3 s. At 1000 km/h the same turns pull
  8.6 g and the worst push (a diagonal) touches -3.0 g. Precision: 1° sideways is within
  0.5° in 1.0 s (16° of bank), 2° in 1.8 s, 5° in 2.9 s, 1° up in 0.7 s; dragging the aim at
  5°/s the path follows about 3° behind sideways and under 1° vertically. Banked 60° or 90°, or inverted,
  with the aim 45° down: it keeps the roll, pulls about 6 g and is on the aim in about 4 s
  (pushing from level takes about 6 s for the same dive). The tests check no flip on dives
  from level (bank under 15°, above -3 g), calm small corrections, and the turn through the
  current roll (bank stays over 60° until near the aim, over 4 g), and following a moving
  aim (5°/s: under 4° behind sideways, 1.5° vertically), and a quick reversal (the new turn
  bites within 1.3 s, never below -2 g).

Interceptor and planet (`tests/ship.rs`, `tests/behaviour.rs`):

- Vertical takeoff: climbs 60 m on Space, then holds height within 0.02 m and drifts
  0.02 m with the controls released.
- In the air at full power: a 90° change of the flight path in 5.2 s at 8.6 g, coordinated
  (no flat yawing), overshoot under 3°. In space a 90° nose turn takes 1.15 s with 0.9°
  overshoot.
- To orbit by pointing and boosting (35° climb until apoapsis 100 km, coast with the assist
  off, circularise at the top): ends in a 104 × 99 km orbit.
- A coasting circular orbit at 120 km stays within ±300 m for a full period and comes back
  within 2 km of its starting point.

## What works weakly

- **Other worlds' close-up ground is plain geometry:** the surface patch has vertex colours
  but no textures. Bright snow and salt flats look washed out. The cloud layer seen from
  above lies on the planet mesh (no height, no shadows on the ground), and between about 9
  and 20 km both it and the cumulus show, which can look doubled.
- **The universe holds still:** planets don't orbit their stars and don't spin, the gas
  giants' storms don't move; only the points of interest go round their planets.
- **The star map is keyboard and mouse only** (no gamepad navigation yet), and the jump has
  no sound of its own.
- **The model's stall is gentle and symmetric.** A wing drop happens only with sideslip, and
  there is no real spin model. In a stall the nose drops about 10° and the recovery dive is
  deep, about 300 m.
- **Flaps add little lift** (landing-configuration stall speed is only 5 km/h lower), so
  approaches are fast, which suits a delta-ish fighter.
- **The instructor on the ground** steers with the nose wheel and rotates to the aim's
  elevation (12° at most). If you aim high early, it pulls the stick back at low speed,
  which is harmless but looks eager.
- **Sound was balanced by measurement, not by ear** (no sound device in the build
  container). The overall mix and the character of the crackle and roar need a real listen.
- **Gamepads are untested on hardware.** The mapping follows Cozy Rally's gilrs code.
- **No collision between the two aircraft,** and the target doesn't react to the player.
- **The F-35 model** is close but not exact: the main gear folds inward in a plausible but
  unverified way, the intake lips read as dark crescents from the front quarter, the fins
  are drawn 15 cm shorter than the physics fin span (to match the real overall height),
  and the afterburner flame uses flat colour bands (no additive blending).
- **Wingtip vapour** needs over about 5 g and is subtle; there are no persistent contrails
  at altitude.

- **Far from home the ground is only the coarse planet mesh** (about 4.7 km between
  vertices), while the physics uses the analytic relief, so low flight far away can look a
  few hundred metres off the ground or clip into it. The edge where the detailed scenery
  ends shows as a line and a colour step when you fly above about 15 km.
- **No re-entry heating, no ship sound of its own** (it reuses the jet's engine synth), no
  docking or space targets yet.
- **The orbit readouts are the only orbit aid:** no navball or orbit line on the HUD.

## What I would tune next

- A proper spin and departure model: asymmetric stall per wing panel with a yaw-rate
  coupling, and a recovery procedure.
- Ground effect in the landing flare, and flaperon/flap lift a little stronger.
- A G-onset model for the pilot (the rate of G matters, not only the level), plus a
  G-suit-style grey-out curve.
- Instructor taxiing: a speed governor and steering along the taxiways.
- Sound: listen and rebalance; stereo position from the camera; sonic boom on fly-bys.
- The target aircraft: random routes, reacting to being chased, formation flying.
