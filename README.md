# Cozy Skies

A proof of concept: flying a fighter jet (an F-35A look-alike) over a procedural valley,
written in Rust with [macroquad](https://macroquad.rs), in the style and on the rendering base
of Cozy Rally. Everything is generated in code: the aircraft, the terrain and airfield, the
HUD and the sound. There are no image or sound files.

The flight model is a 6-DOF rigid body with per-surface aerodynamics (wings, stabilators,
fins, fuselage), an afterburning engine with spool lag, and spring/damper landing gear with
brakes and nose-wheel steering, stepped at a fixed 240 Hz. By default you fly it in
**instructor mode**: point the mouse where you want to go, and an instructor flies the
controls there, through the same physics, alpha/G limiter included.

The world is a small planet (600 km radius) you can fly all the way around and leave: the
air thins out to vacuum between 60 and 85 km, gravity is a real central field, and with
enough speed you are in orbit. For that there is a second craft, the **Shrike**, a light
VTOL space interceptor with thrusters and flight assist (Tab switches between the two).

## Build and run

```sh
cargo run --release -p skies_game          # the game (binary: cozy_skies)
cargo test --release --workspace           # unit and behaviour tests
cargo run --release -p skies_core --example flightlab   # headless flight scenarios
cargo run --release -p skies_core --example aimlab      # mouse-aim feel: bank, wobble, time to aim
```

Rust 1.88+ (edition 2024). On Linux the audio backend needs the ALSA headers
(`libasound2-dev`) and macroquad needs the usual X11/GL development packages. Gamepads use
gilrs: always on Windows and macOS; on Linux they are opt-in because gilrs needs libudev
headers (`libudev-dev`):

```sh
cargo run --release -p skies_game --features gamepad-linux
```

## Controls

The game starts on the runway threshold, engine at idle, held by the parking brake. The mouse
is captured right away; Esc releases it, and a click captures it again.

| Keyboard and mouse | |
|---|---|
| Mouse | Aim: where the instructor flies (instructor mode) |
| W / S | Throttle up / down |
| W held at 100 % | Afterburner (on while you keep holding W at full throttle) |
| A / D | Roll (in instructor mode they take over roll while held) |
| Q / E | Rudder and nose-wheel steering |
| Arrows | Stick: Up = nose down, Down = nose up, Left/Right = roll. In instructor mode they take over that axis while held |
| G | Landing gear |
| F | Flaps (0, takeoff, landing) |
| B (hold) | Airbrake and wheel brakes |
| C | Camera: chase / cockpit |
| Right mouse or Left Ctrl (hold) | Free look |
| R | Reset to the runway threshold |
| V | Instructor / manual |
| L | Fly-by-wire limits on / off (9 g, 24° alpha, roll-rate command) |
| T | Trim to the current stick (manual mode) |
| P | Pause |
| H or F1 | Help |
| Tab | Switch to the space interceptor (and back) |

**The interceptor (Shrike)** starts standing on the apron. It always flies by mouse aim: it
goes where the nose points.

| Keyboard and mouse | |
|---|---|
| Mouse | Point the nose |
| W / S | Main drive throttle (hold W at 100 % for boost) |
| Space / Left Shift | Thrust up / down: lift off, hover, land |
| Q / E | Strafe left / right |
| A / D | Roll |
| F | Flight assist on / off |
| B (hold) | Retro thrust (and brakes on the ground) |
| G | Landing legs |
| L | G limiter on / off |
| C, R, P, H | Camera, reset (back to the pad), pause, help |

On a gamepad the right stick's vertical axis is thrust up / down and X toggles the assist.

| Gamepad (Xbox names) | |
|---|---|
| Left stick | Aim (instructor) / stick (manual) |
| Right stick X | Rudder |
| RT / LT | Throttle up / down |
| RT at 100 %, or RB (hold) | Afterburner |
| LB + right stick | Free look |
| A | Gear |
| X | Flaps |
| B (hold) | Airbrake and wheel brakes |
| Y | Camera |
| Back | Instructor / manual |
| Start | Reset |
| D-pad up / down | Limiter / help |

## How to fly

**Takeoff:** hold W (keep holding it at 100 % for the afterburner) and keep the aim on the runway centre line.
At about 250 km/h move the mouse up a little (8–10° above the horizon): the instructor rotates,
and the jet lifts off around 280–300 km/h. Press G to raise the gear and F twice for flaps up.

**Turning:** put the aim where you want to go. The instructor flies there arcade style: small
corrections with a little bank and rudder, big turns rolled and pulled, and targets below the
nose by pushing over with the wings level (no flipping upside down to dive). If you've
already rolled (A/D) or are upside down, it turns through that roll and pulls instead. Small
corrections are flown precisely (a degree or two lands within half a degree in about a
second), and when you drag the mouse steadily the jet follows the movement rather than
lagging behind it. Flick the aim the other way mid-turn and the jet unloads, rolls and pulls
into the new turn within about a second. At low speed it
won't let the aim pull you into a stall-climb. The limiter keeps you under 9 g and 24° angle
of attack. Hard turns bleed speed, so add power. With the
limiter off (L) you can stall the wing or pull past 9 g: the screen greys out and, held long
enough, you black out and lose control for a few seconds.

**Landing:** slow to about 300 km/h, gear down (G), landing flaps (F until FLAPS 2), and aim
at the runway threshold. Hold about 285 km/h with the throttle. Over the threshold, raise the
aim slightly to flare. Touch down below ~3 m/s sink, then hold B to brake. A hard touchdown
(over about 4 m/s) or one without the gear is a crash; R resets.

**Manual mode (V):** the stick flies the aircraft without the instructor. As on a fly-by-wire
jet, roll is a rate command (full stick about 200°/s at any speed, the bank holds when you let
go) and pitch is G- and alpha-limited; L switches both off and puts the stick straight on the
surfaces. T trims the current stick position.

**Going supersonic:** with full afterburner and a slight descent the jet goes through Mach 1
above about 3 km: a vapour cone flashes around it and the sonic boom cracks.

A second aircraft flies a loop around the valley as a target to chase; the HUD marks it.

### Flying the interceptor

**Lift off and hover:** hold Space. The thrusters lift it, the gear comes up with G, and
when you let go it holds its height and position (flight assist). Q / E slide it sideways,
Shift lowers it. To land, lower the legs (G) and hold Shift: with the legs down the assist
limits the sink rate near the ground, so it settles gently.

**Flying:** throttle up (W) and point with the mouse. The assist kills sideways and vertical
drift, so the ship goes where it points, like an arcade fighter, and in the air it banks into
turns by itself. Turns are fast (a 90° change of direction in about 5 s at 8–9 g in the
air, a 90° nose flip in about 1.1 s in space).

**To orbit:** point about 35° up and boost (hold W at full throttle). Watch the readout
below the centre: AP (apoapsis) climbs. At about 100 km apoapsis, cut the throttle (S), press
**F to switch the assist off** and let the ship coast up. Near the top (vertical speed close
to zero), switch the assist back on, point the nose along the horizon in the direction of
travel and boost until PE (periapsis) is above 85 km: you are in orbit. ORBIT shows the
period (about 35 minutes). With the assist on the ship keeps flying where it points, which in
orbit means following the curve of the planet only when the nose follows it, so cruise in
orbit with the assist off and use it for manoeuvres.

Above 85 km there is no air: no lift, no drag, the fog and the sky fade to black, the stars
come out and the planet's limb glows. The speed tape shows true speed there (and the
altitude tape kilometres above 20 km).

## Flight lab (headless)

`cargo run --release -p skies_core --example flightlab -- [scenario] [--csv DIR] [--plot cols] [-q]`

Scenarios: `all` (default), `takeoff`, `takeoff-dry`, `takeoff-rolling`, `level`, `perturb`,
`turn`, `turn-nolim`, `stall`, `stallspeed`, `stallspeed-landing`, `brakes`, `brakes-mil`,
`landing`, `drop-soft`, `drop-hard`, `drop-gearup`, `topspeed`, `roll`, `polar`. It prints metrics per scenario and text plots of time series (speed, altitude,
alpha, G, pitch, ...). `--csv` writes the samples for spreadsheets or plotting. All aircraft
constants live in one place: `crates/skies_core/src/params.rs`.

## Test hooks (environment variables)

| Variable | |
|---|---|
| `SKIES_WINDOW=1600x720` | Window size |
| `SKIES_SEED=7` | Terrain seed |
| `SKIES_SPAWN=air\|approach\|runway27\|pad\|orbit\|high40` | Start in the air, on approach, on the other runway end, on the apron pad, in a 120 km circular orbit, or at 40 km (any number of km) |
| `SKIES_SHIP=1` | Start in the space interceptor |
| `SKIES_MANUAL=1` | Start in manual mode |
| `SKIES_TRAFFIC=0` | No target aircraft |
| `SKIES_CAM=chase\|cockpit\|orbit:yaw,pitch,dist\|fixed:ex,ey,ez,tx,ty,tz` | Camera |
| `SKIES_FOV=40` | Field of view override (degrees) |
| `SKIES_AUTO=takeoff\|turn\|dive\|chase\|land\|boom` | Scripted pilot through the normal inputs (interceptor: `hover`, `climb`, `turn`) |
| `SKIES_SHOTS=3,9,13` `SKIES_SHOT_DIR=dir` | Screenshots at these simulation times |
| `SKIES_FIXED_DT=0.05` `SKIES_EXIT_AFTER=20` | Fixed frame step and exit time (deterministic headless runs) |
| `SKIES_HUD_DEMO=stall,grey,...` | Force HUD states for screenshots |
| `SKIES_AUDIO_WAV=out.wav` | Render the sound to a WAV on the simulation clock |
| `SKIES_QUALITY`, `SKIES_NOSHADOW`, `SKIES_DYNRES` | Rendering quality |

Example of a headless screenshot run:

```sh
SKIES_AUTO=takeoff SKIES_FIXED_DT=0.1 SKIES_SHOTS=5,15,30 SKIES_EXIT_AFTER=30.2 \
  xvfb-run -a -s "-screen 0 1280x720x24" ./target/release/cozy_skies
```

## Layout

- `crates/skies_core`: the simulation without graphics: atmosphere, aerodynamics
  (`aero.rs`), aircraft rigid body (`aircraft.rs`), engine, gear, aircraft parameters
  (`params.rs`), instructor and limiter (`control.rs`), terrain and airfield, the fixed-step
  world (`sim.rs`), the target aircraft (`traffic.rs`) and the flight lab (`lab.rs`).
  Behaviour tests are in `tests/behaviour.rs`.
- `crates/skies_game`: the window: rendering (`render/`, from Cozy Rally), the scenery
  (`scene/`), the jet model (`models/`), HUD (`hud/`), sound (`audio/`), cameras, input and
  particle effects.

See `NOTES.md` for decisions, results and known weaknesses.
