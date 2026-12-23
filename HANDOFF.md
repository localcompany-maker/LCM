# LCM handoff: AI-controlled character in Unity

**Goal:** a local LLM (Ollama) controls a character in Unity.
**Status, 22 December 2026:** motion fixes are on the branch `fix/motion-math-v1`, not merged. They include fixes from the review in issue #1, and pass 59 checks outside Unity. The second live Unity test (commit `99881a9`) passed 5 of 5 steps. Foot locking was added after that and has **not been run in Unity yet**. The AI command layer is not built.

**Do this first**

1. Make the controller changes in section 2.
2. Run the Unity tests in section 3.
3. Merge if the tests look good, then build the first milestone in section 6.

## 1. What changed

| File | Before | Now |
|---|---|---|
| `GaitMath.cs` | Planted feet slid at up to about 1 m/s walking forward | Feet stay planted in a straight line. 60% stance, 40% swing |
| `ObstacleSteer.cs` | Stopped about 0.48 m from an obstacle and stayed there | Steers around it, about 0.27 m clear in tests |
| `ObstacleSteer.cs` | Ignored obstacles it already overlapped | Detects them, and can still back away |
| `ObstacleSteer.cs` | Called `ClosestPoint` on colliders that don't support it | Checks the collider type first |
| `ReachSolver.cs` | Accepted a foot range only about 1.2 cm deep | Accepts 15–115° knee bend. 15–25° is now a preference |
| `ReachSolver.cs` | Hip slide was approximate; clamping could change foot height | Hip slide is exact; clamping keeps foot height |
| `ReachSolver.cs` | Posture choice and foot reach used different height ranges | Both use the same seated range |
| `MotionBlend.cs` | Walking limbs ignored a lower speed limit | Lower limits work. Default raised from 3.0 to 5.5 m/s |

| `FootLock.cs` (new) | Feet slid when turning, stopping and walking curves | Planted feet are held in the world; the character steps when it turns on the spot |

Also added: a test runner in `tests~/`, and README updates.

## 2. What to change in your controller

- **Call `AdvancePhase` once per frame with the real forward speed.** Use a negative value for backward. Stride length now comes from this, not from `intensity`.
- **Pass `maxSpeedOverride = 0` for walking limbs,** unless you want slower feet. A low value now makes feet lag. Your current `3.2` is only just enough at 0.85 m/s, and too low above that.
- **Multiply walking speed by `outBrakeScale`,** and turn toward `outDir` at a limited rate. The tests use your 210°/s.
- **Update footstep sounds or events.** Left heel-strike is now at phase `0.4 PI` (was `0.5 PI`) and left toe-off at `1.6 PI`. The right foot is `PI` later.
- **Add foot locking.** Keep one `FootLock` per foot. Call `Evaluate` on both every frame while standing or walking, between `EvaluateFootTarget` and smoothing, even at zero speed. Use its outputs for smoothing and for `EvaluateKneeHint`. Call `Reset` on both after a teleport, a stand-up, or when leg control starts again. Don't call it while seated.
- **Turn on the spot at about 120°/s.** At 210°/s a planted foot has to pivot up to 44°; at 120°/s it is 16°.
- **Hold planted feet harder.** Use `IsPlanted` to raise the joint's strength and damping over about 0.1 s. Don't soften the swinging foot: it already trails by 8–10 cm.
- **Tell `ReachSolver` the current posture.** Use the new `UpdateSkeletonMetrics` overload with `currentPosture` as the last argument. Without it, posture is guessed from hip height, which fails on tall stools.
- **Set `ObstacleLayers`** to skip character layers if you can. It saves physics time.
- **Use a foot smoothing rate of at least 60 /s once takeover is done,** or no smoothing. At 18–25 /s, feet land short and then slide 4–7 cm per step at 0.85 m/s (8–12 cm at 1.2 m/s). At 60 /s it is 1–2 cm.
- **Ramp speed down over about 0.15 s when blocked,** instead of setting it to 0. An instant stop makes the feet jump, and the ramp covers only about 6 cm.
- **After standing up, pass the old seat as `secondaryIgnoreRoot`** in the new `EvaluateSteering` overload. Drop it after about 2.5 s.
- **Report `blocked`** after 1 s of continuous `outBlocked`, or after 8 s without getting at least 0.15 m closer than the closest point so far. A 3.5 s window gave up on 74 of 570 successful walks in the random rooms; this rule gave up on 5 and still caught all 30 stuck ones.
- **Call `EvaluateSteering` every frame and `ResetCache` at each new movement command.** A scan is now spread over several frames, at most 4 casts in each.
- **Report `blocked` at once when `DetourExhausted` is true.** No 1 s wait is needed.
- **Keep your 0.3 s speed ramp.** Stride now follows speed exactly, so an instant speed change makes the feet jump.
- **Treat `recommendedHipSlide` as a suggestion.** It can be non-zero even when the foot target is viable.
- **Check seated actions.** `SelectViablePosture` now picks seated for foot targets at about 0.69–1.02 m with the default skeleton while standing (was about 0.54–1.31 m).

## 3. What to test in Unity

| Test | Good result |
|---|---|
| Walk straight at 0.5 and 1.2 m/s | Planted feet don't move |
| Start and stop with the 0.3 s ramp | Feet don't snap; slight slide is expected |
| Turn 90° and 180° on the spot | Takes small steps; planted feet don't slide |
| Walk a curve | Planted feet stay put |
| Stop mid-stride | Finishes the step, then stands with feet together |
| Walk backward | Toe lands first, heel leaves last |
| Stand beside a detailed mesh corner | Doesn't walk into it |
| Table in the way | Walks around it without touching |
| Wall end in the way | Follows the wall, then continues to the goal |
| Doorway about 1.2 m wide | Walks straight through |
| Start against furniture | Can back away |
| Seated foot reach | Normal targets accepted, no jumps at the limits |
| Several characters near obstacles | Frame time stays under 11.1 ms (90 Hz) |

If something looks wrong, try these values first:

| Problem | Setting | Value now |
|---|---|---|
| Too close to, or too far from, furniture | `ProbeRadii` | 0.24 / 0.27 / 0.27 m |
| Weaves or turns too sharply | `SteerSmoothing` (lower is smoother) | 0.35 |
| Takes long detours, or keeps changing side | `SameSideBonus` (higher commits more) | 0.50 |
| Gives up too early, or walks along walls too long | `MaxDetour` | 3.5 m |
| Reacts too late or too early | `ProbeRange` | 1.15 m |
| Physics cost too high | `ObstacleScanInterval` (higher is cheaper) | 0.055 s |
| Steps too often, or too late, when turning | `IdleStepYawDeg`, `IdleStepDistance` | 25°, 0.08 m |
| Turning steps look too slow or too fast | `StepDuration` | 0.32 s |
| Feet lag behind | `DefaultWalkLimbSpeed` | 5.5 m/s |

To run the tests without Unity (needs Mono):

```
mcs -langversion:4 -warn:4 -out:tests.exe src/*.cs tests~/*.cs && mono tests.exe
```

## 4. Known limits

- Fast turns on the spot make planted feet pivot, and feet can twist up to about 50° from the body.
- Dead ends stop the character. Local steering can't solve them.
- It can take a longer way around, or get stuck, in cluttered rooms.
- Near obstacles it uses about 130–200 physics casts per second (17 at most in one scan, 4 at most in one frame), up from about 54. The first version of this branch used 240–480, and up to 36 in one scan.
- Above about 1.45 m/s, the foot speed limit makes swinging feet lag.
- `SmoothStepRotation` and `EvaluatePivotYaw` were not changed or tested.
- The tests use box obstacles only, not real Unity physics.

## 5. Your setup and the review

**Setup, from your answers in issue #1**

- Unity 2018.1.9f2, inside an existing VR app that loads plugin scripts at runtime
- VR on an RTX 4090 PC; Ollama on a second computer, usually with a 7B–14B model
- A local HTTP helper already connects Ollama to the plugin
- First actions: `walk_to`, `stop`, `turn_to`, `look_at`, `sit` / `stand_up`, `reach_for`
- New commands interrupt; `stop` skips the LLM; one character first; no NavMesh
- You own the plugin, the Ollama bridge and VR testing. Work on the four math modules and tests is shared.

**Review findings**

| Finding | Result |
|---|---|
| Too many physics casts | Fixed, with a change: headings are screened at the height where the obstacle was hit, not at the hip. A hip-only check misses low tables |
| No wide search after a failed close escape | Fixed |
| Mesh corners missed when overlapping | Fixed with 5 rays. The `bounds` fallback was not used, because a room mesh contains the character and would always block |
| Smoothing could steer into the wall | Fixed |
| Side forgotten too quickly | Added 0.4 s of memory. It made no difference by itself; a stronger preference for the chosen side did (next row) |
| Weaving between two close pieces | Improved: `SameSideBonus` raised from 0.15 to 0.50. Direction changes went from 8 to 3, and turning from 422° to 326° |
| Late turn-in at 0.55 m | Not changed. Measured turn-in starts at 1.11 m |
| Hit buffer too small | Fixed: 128 entries, plus `ObstacleLayers` |
| Ankle timing | Fixed, and reversed for walking backward |
| Foot slide while starting | Reduced from 0.47 to 0.31 m/s with your 0.3 s ramp |
| Negative `dt` | Fixed |
| Hip slide for targets behind | Fixed: -0.21 m instead of -1.79 m |
| Posture choice changed while seated | Fixed: uses leg length and saved upright proportions |
| Tall stools | Fixed when you pass the current posture |
| Speed limit jump at the end of takeover | Fixed |

**About the weaving:** between two close pieces of furniture, the first one hides the better side. The character starts right, then corrects left once it can see the gap. It now stays on its chosen side more, so it turns less but may take a longer way round (9.5 s instead of 7.3 s in the test). In 600 random rooms not used for tuning, it reached the goal in 570, up from 537, and passed closer than 0.2 m in 9, down from 22. Path planning is still needed for the rest.

**Still needed from you**

1. Results of the Unity tests in section 3, ideally with a short video.
2. Frame time near obstacles, before and after.
3. Whether 5.5 m/s causes overshoot on the physics joints.

### Live test 1

| Step | Result | Follow-up |
|---|---|---|
| Straight walk | Pass, 3.3–3.9 cm foot slide | The math and smoothing explain about 0.8 cm. The rest is probably the physics joints |
| Wide wall | Fail, never blocked | Fixed: blocked after a 3.5 m detour, about 9 s in the test |
| Table | Pass, 25 cm clearance | None |
| Chair to bed | Pass | None |
| Cluttered room | Pass, but 29.8 ms p95 | Casts spread over frames. They are unlikely to be the main cause, so measure the other parts |
| Foot jump of 22–25 cm at the wall | Not reproduced; the math gives 3.8 cm | Log target, smoothed and joint positions |

**The cost of `MaxDetour`:** in the 600 random rooms the character now reaches the goal in 560, down from 570, because it gives up on some long ways round.

### Live test 2

All 5 steps passed on `99881a9`. The wide wall blocks after about 8 s, and the 22–25 cm foot jump is gone. Steering costs under 0.1 ms per frame, so it was not the cause of the slow frames. The remaining spikes are elsewhere in the controller or in physics catch-up steps.

**Foot trace:** in the sample rows, most of the 3 cm of joint drift happens while the foot is still up to 1 cm above the floor. That is a late landing, not sliding. Measure slide only while the joint is within 3 mm of its resting height.

**Foot locking in simulation,** with a spring that trails like your joint. Values are the worst joint slide in one contact:

| Movement | Without | With |
|---|---|---|
| Straight walk, 0.85 m/s | 2.0 cm | 1.0 cm |
| Walk, then stop | 15.0 cm | 1.0 cm |
| Turn 180° on the spot | 31.2 cm | 0.4 cm |
| Walk a 1 m circle | 9.7 cm | 1.2 cm |

Tried and dropped: landing the foot early (little gain, longer leg stretch), and aiming ahead to cancel joint lag (more slide).

## 6. Suggestions for the AI part

**The LLM decides what to do. The motion code decides how, every frame.** A slow model then never freezes the character.

```
user or scene event -> Ollama -> check the reply -> run the action -> done / blocked / failed -> Ollama
```

Example reply from the model:

```json
{ "action": "walk_to", "target": "chair_1" }
```

- **Start with `walk_to`, `look_at` and `stop`.** Trigger them through your text-command bridge before letting Ollama send them.
- **Use named targets only.** The LLM never gives coordinates or joint angles.
- **Fix the reply format** with a JSON schema in Ollama's `format` field, and use a low temperature.
- **Check every reply in Unity.** Reject unknown actions and targets.
- **Use a coroutine with a timeout.** Never wait in the frame loop, and drop replies that are older than the latest command.
- **Keep the prompt short:** posture, current action, last result, and the 5–10 nearest objects with distances.
- **Keep `stop` outside the LLM** so it always works at once.
- **Measure frame time while the model is answering.** Ollama runs on a second computer, so this should mostly be network and parsing cost.

**First milestone:** the user says "go to the chair". The character walks there around a table, looks at the user and reports `done`.

## 7. Future changes, in order

1. **Tune foot locking in Unity,** including joint strength for planted feet.
2. **Command layer.** One class that takes an action and target, runs it, and reports the result.
3. **Connect it to your existing Ollama bridge.** Keep the two separate, so the model can be swapped.
4. **Path planning.** Waypoints or a small runtime grid, since there is no NavMesh, with `ObstacleSteer` for local avoidance.
5. **Posture scoring.** Combine spine, knee and hip-slide cost, and switch only when the new posture is clearly better.
6. **Sit, reach and gestures,** once the first milestone works.
7. **Better foot contact.** Roll from heel to toe, with the ankle rising as the heel lifts.

Keep the README's limits throughout: Unity 2018.1, C# 4.0, one class per file, and no per-frame memory allocation.

## 8. How to merge

Open the [comparison with `main`](https://github.com/localcompany-maker/LCM/compare/main...fix/motion-math-v1), create a pull request and merge it once the Unity tests look good. To go back, use **Revert** on the merged pull request.

Related: [issue #1](https://github.com/localcompany-maker/LCM/issues/1) has the original questions and suggestions. This page replaces it as the main reference.
