# Procedural Character Motion Math Review Bundle

**Start here:** [HANDOFF.md](HANDOFF.md) lists what changed, what to test, open questions and next steps. [REACH_AND_CONTACT.md](REACH_AND_CONTACT.md) explains reaching, leg length and uneven ground step by step.

Standalone C# math modules extracted from a procedural humanoid locomotion and IK controller for external mathematical and algorithmic review.

All modules depend only on `System` and `UnityEngine` (`Vector3`, `Quaternion`, `Mathf`, `Physics`, `Collider`, `Transform`) with zero application-specific framework dependencies.

## Runtime Constraints

Any suggested improvements must respect the following target runtime constraints:

1. **Unity 2018.1 / C# 4.0 (`mcs -langversion:4 -warn:4`)** — no C# 6+ syntax (no string interpolation, null-conditional `?.`, expression-bodied members, tuples, or `in`/`ref` struct returns).
2. **Single-class / zero-nested-type / zero-lambda friendly** — compatible with strict Unity runtime script loaders: one public class per file, no nested classes/structs/enums, no lambdas or closures, no LINQ.
3. **90 Hz VR frame budget & zero per-frame GC allocations** — hot paths must allocate zero managed heap memory (`Physics.*NonAlloc` with preallocated `RaycastHit[]` buffers, no per-frame `string.Format` or `Collider.name` lookups).

## Modules & Review Questions

### 1. `src/GaitMath.cs` — Bipedal Gait & Foot-Placing Kinematics
- **Current approach:** 60% stance / 40% swing foot curve (linear stance matched to ground speed, cubic Hermite swing), inverted-pendulum vertical bob (`-Abs(sin)`), lateral pelvis sway, contrapposto chest counter-rotation, knee pole hints, and opposing arm pendulum swing.
- **Review questions:**
  - `src/FootLock.cs` holds planted feet in world space and steps when turning on the spot. How should the physics joint be driven so the real foot matches it?
  - What is the cleanest analytical 2-bone leg IK + ankle-pitch formulation for a 90 Hz VR budget?

### 2. `src/MotionBlend.cs` — Controller Smoothing & Transition Dynamics
- **Current approach:** Frame-rate-independent exponential smoothing (`1 - exp(-k * dt)`), takeover ramp, linear per-frame velocity caps (separate core `1.8 m/s` vs. limb `2.2–5.5 m/s` caps), `Quaternion.Slerp` + `RotateTowards` (`240 deg/s`), and collinearity-guarded `SafeLookRotation`.
- **Review questions:**
  - What is the cleanest closed-form critically damped second-order spring-damper (`zeta = 1`) for both `Vector3` positions and `Quaternion` orientations in C# 4.0 without overshoot or instability under variable `dt`?
  - How should velocity caps interact with spring state so clamping doesn't inject energy or lag during sudden target switches?

### 3. `src/ObstacleSteer.cs` — Zero-GC Obstacle Probing, Braking & Steering
- **Current approach:** 3-height `Physics.SphereCastNonAlloc` probes (shin `0.45 m`, hip `0.95 m`, chest `1.35 m`) into a shared `RaycastHit[128]` buffer throttled to ~18.2 Hz (`0.055 s`), 8-slot context steering around obstacles, linear braking ramp (`0.90 m` to `0.45 m`), close-contact (`<= 0.10 m`) outward-normal recovery via `ClosestPoint`, wall-exit dot-product check (`>= -0.15`), and `±tangent` escape fallback.
- **Review questions:**
  - How can we escape concave dead ends, which local steering cannot solve, without a full NavMesh?

### 4. `src/ReachSolver.cs` — Skeleton-Relative Reach Envelopes & Posture Viability
- **Current approach:** Computes live humanoid segment lengths and vertical landmarks (`floorY`, `pelvis`, `abdomen2`, `chest`, `neck`, `head`) to evaluate reach envelopes across Standing, Seated, Kneeling, and Reclined postures. Enforces biomechanical constraints: seated posture anchors pelvis height with minimal vertical spine excursion, while comfortable foot/leg reach sits in the skeleton-relative band between upper waist (`abdomen2`) and neck height with a preferred `15°–25°` knee bend (up to `115°` is still viable).
- **Review questions:**
  - How can we generalize the posture-viability score into a smooth continuous cost function (combining spine deflection, knee/elbow comfort angles, and root-slide distance) so transitions between postures don't chatter near boundaries?
  - What is the best way to clamp out-of-envelope targets onto the nearest reachable surface without causing sudden jumps when a target crosses above neck height or inside minimum leg bend?

## Tests

The math can be tested without Unity, using Mono and a small `UnityEngine` stand-in (box obstacles only):

```
mcs -langversion:4 -warn:4 -out:tests.exe src/*.cs tests~/*.cs && mono tests.exe
```

Unity ignores the `tests~` folder because its name ends in `~`.
