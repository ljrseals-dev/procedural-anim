# procedural-anim

![viewport](docs/viewport.gif)

*Rendered by the engine's own software renderer and GIF encoder (`examples/viewport.cpp`). No dependencies beyond the C++17 standard library.*

Header-only C++17 toolkit for runtime procedural animation in games and cartoons. No dependencies. Engine-agnostic (swap `Vec3`/`Quat` for your engine's types).

Core idea: **layering**. A keyframed or mocap base pose is corrected by cheap analytic or spring-based procedural offsets, in this order:

```
base pose -> pelvis offset -> leg IK (weighted by foot contact) -> foot tilt -> secondary springs/chains -> noise
```

## Modules (`include/pa/`)

| Header | What it does |
|---|---|
| `math.hpp` | `Vec3`, `Quat`, `NLerp`, `Slerp`, `FromTo` (no NaN on degenerate input) |
| `ik.hpp` | `TwoBoneIK`: analytic leg/arm solver with pole vector, no `acos`, no sign flips |
| `foot.hpp` | `SolveLeg`, `SlopeAlignment`, `PelvisSolver`: terrain adaptation with contact weight, smooth slope tilt, no hard threshold |
| `spring.hpp` | `CriticallyDamped` (closed form, for smoothing outputs) and `Spring<T>` (underdamped, for overshoot) |
| `noise.hpp` | Seeded value noise, fBm, `Breathing` idle |
| `chain.hpp` | `VerletChain` for tails, ropes, tentacles |
| `cartoon.hpp` | `SquashStretch` (volume-preserving), `EaseInBack` (anticipation), `EaseOutBack` (overshoot), `AnimateOnTwos` |
| `boids.hpp` | Flocking for crowds and swarms |

## Engine layer (`include/eng/`)

An Unreal-style runtime in pure C++17 that hosts the `pa::` modules as components.

| Header | What it does |
|---|---|
| `core.hpp` | `World` > `Actor` > `Component`. Fixed-timestep `Step()`/`Tick(dt)` (spiral-of-death cap), tick groups (`PrePhysics`, `Physics`, `PostPhysics`), `BeginPlay`/`Tick`/`EndPlay`, safe spawn/destroy from inside `Tick` |
| `components.hpp` | `BallComponent`, `TailComponent`, `FlockComponent`, `WalkerComponent` (gait + pelvis + leg IK on terrain), `LissajousMover`, `HudComponent` |
| `canvas.hpp` | Software renderer: anti-aliased circles, ellipses, lines, triangles, clipped viewports, 3x5 bitmap font |
| `gif.hpp` | Animated GIF89a encoder (LZW, fixed palette), no libraries |
| `engine.hpp` | `RenderGif(world, views, settings, path)`: step, draw, encode |

```cpp
#include "eng/eng.hpp"
using namespace eng;

struct Spin : Component {                       // your own component
    void Tick(float dt) override { GetOwner()->transform.position.x += dt; }
};

World world;
Actor& a = world.Spawn("Ball", {0, 5, 0}, /*viewport=*/0);
a.AddComponent<BallComponent>();
a.AddComponent<Spin>();
world.Tick(1.0f / 144.0f);                      // call every frame with real dt; runs whole 60 Hz steps
```

Run `pa_viewport` (or `g++ -std=c++17 -Iinclude examples/viewport.cpp -o v && ./v out.gif`) to render the demo above.

## Quick start

```cpp
#include "pa/pa.hpp"
using namespace pa;

PelvisSolver pelvis;
// each frame, after sampling the base animation:
float off = pelvis.Update(groundAnkleYL - animAnkleYL, groundAnkleYR - animAnkleYR, dt);
Vec3 hip = animHip + Vec3{0, off, 0};
LegResult L = SolveLeg(hip, animAnkleL, groundHitL, {0,1,0}, forward, legParams, contactWeightL);
// write L.knee / L.ankle to the rig, apply L.footRot on top of the animated foot rotation
```

Cartoon feel:

```cpp
Spring<Vec3> follow; follow.SetDamping(180, 0.3f);   // bouncy follow-through
follow.Step(goal, dt);
Squash s = SquashStretch(velocity, 8.0f, 1.5f);       // scale s.along on s.axis, s.perp on the others
float t = AnimateOnTwos(time);                         // 12 poses/sec at 24 fps
```

## Build and test

```
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

No CMake? Everything is header-only:

```
g++ -std=c++17 -Iinclude tests/test_main.cpp -o t && ./t
g++ -std=c++17 -Iinclude tests/test_edge.cpp -o e && ./e
```

## Examples (`examples/`)

| Binary | Shows |
|---|---|
| `pa_demo` | Foot IK on a 20 degree ramp with pelvis smoothing, plus cartoon and breathing samples |
| `pa_cartoon_ball` | Bouncing ball: stretch in flight, squash on impact, posed on twos |
| `pa_tail_chain` | Verlet tail following a swaying hip |
| `pa_flock` | 40 boids converging; prints centroid, spread, speed |
| `pa_viewport` | Full engine demo: 4 actors in a 2x2 viewport, rendered to `viewport.gif` |

## Tests (`tests/`)

- `test_main.cpp`: core behavior (quaternions, IK, foot solve, springs, cartoon helpers, chain, boids).
- `test_edge.cpp`: invariants and degenerate input: 500 random IK targets and poles (no NaN, bone lengths preserved), no-hit and upside-down ground normals, pelvis clamps, spring stability at huge `dt`, seeded noise determinism, negative time on twos, empty/single-boid flocks.

- `test_engine.cpp`: lifecycle order, tick-group order, deferred spawn/destroy, fixed-timestep determinism and the sub-step cap, canvas clipping and coverage, GIF structure and quantization bound, and component invariants (ball stays in bounds, tail keeps segment lengths, flock stays boxed, walker keeps bone lengths with planted soles on the terrain).

Examples are also registered as CTest smoke tests.

## Design notes

- Smooth every procedural output (pelvis, foot target, weights) with `CriticallyDamped` so nothing pops.
- Drive `ikWeight` from the animation's contact phase: IK a foot only while planted.
- `ground.point` is the raycast surface hit; the ankle offset is added inside `SolveLeg` (don't add it twice).
- Quaternion blends use `NLerp`/`Slerp`, never component scaling.

## Roadmap

Hot-reload scene files, 3D camera and mesh skinning, FABRIK/CCD for long chains, look-at/aim IK, foot locking with stride warping, 2D skeleton (cutout) support, smear frames.

MIT licensed.
