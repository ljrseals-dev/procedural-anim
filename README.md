# procedural-anim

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
./build/pa_demo
```

## Design notes

- Smooth every procedural output (pelvis, foot target, weights) with `CriticallyDamped` so nothing pops.
- Drive `ikWeight` from the animation's contact phase: IK a foot only while planted.
- `ground.point` is the raycast surface hit; the ankle offset is added inside `SolveLeg` (don't add it twice).
- Quaternion blends use `NLerp`/`Slerp`, never component scaling.

## Roadmap

FABRIK/CCD for long chains, look-at/aim IK, foot locking with stride warping, 2D skeleton (cutout) support, smear frames.

MIT licensed.
