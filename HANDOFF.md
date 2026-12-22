# LCM handoff: AI-controlled character in Unity

**Goal:** a local LLM (Ollama) controls a character in Unity.
**Status, 22 December 2026:** motion fixes are on the branch `fix/motion-math-v1`, not merged. They pass 22 checks outside Unity and have **not been run in Unity yet**. The AI command layer is not built.

**Do this first**

1. Make the controller changes in section 2.
2. Run the Unity tests in section 3.
3. Answer questions 1–5 in section 5.
4. Merge if the tests look good, then build the first milestone in section 6.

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

Also added: a test runner in `tests~/`, and README updates.

## 2. What to change in your controller

- **Call `AdvancePhase` once per frame with the real forward speed.** Use a negative value for backward. Stride length now comes from this, not from `intensity`.
- **Pass `maxSpeedOverride = 0` for walking limbs,** unless you want slower feet. A low value now makes feet lag.
- **Multiply walking speed by `outBrakeScale`,** and turn toward `outDir` at a limited rate. The tests used 240°/s.
- **Update footstep sounds or events.** Left heel-strike is now at phase `0.4 PI` (was `0.5 PI`) and left toe-off at `1.6 PI`. The right foot is `PI` later.
- **Treat `recommendedHipSlide` as a suggestion.** It can be non-zero even when the foot target is viable.
- **Check seated actions.** `SelectViablePosture` now picks seated for foot targets at about 0.69–1.02 m with the default skeleton while standing (was about 0.54–1.31 m).

## 3. What to test in Unity

| Test | Good result |
|---|---|
| Walk straight at 0.5 and 1.2 m/s | Planted feet don't move |
| Start and stop suddenly | Feet don't snap |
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
| Reacts too late or too early | `ProbeRange` | 1.15 m |
| Physics cost too high | `ObstacleScanInterval` (higher is cheaper) | 0.055 s |
| Feet lag behind | `DefaultWalkLimbSpeed` | 5.5 m/s |

To run the tests without Unity (needs Mono):

```
mcs -langversion:4 -warn:4 -out:tests.exe src/*.cs tests~/*.cs && mono tests.exe
```

## 4. Known limits

- Feet still slide when turning on the spot.
- Dead ends stop the character. Local steering can't solve them.
- It can weave between two close pieces of furniture.
- Near obstacles it uses about 240–480 physics casts per second, up from about 54.
- Above about 1.45 m/s, the foot speed limit makes swinging feet lag.
- Walking backward uses the forward heel-to-toe motion, so it may look wrong.
- `SmoothStepRotation` and `EvaluatePivotYaw` were not changed or tested.
- The tests use box obstacles only, not real Unity physics.

## 5. Information needed

**Most important**

1. **Where does this run?** Your own Unity project or an existing app? Does it block network or file access for scripts?
2. **Which Ollama model and GPU?** Does the same GPU render VR?
3. **How do scripts reach Ollama?** Direct HTTP, a helper program, or not yet?
4. **Which actions come first?** Pick up to five.
5. **What does the controller script look like?** Share or describe the code that calls these modules.

**AI behavior**

6. What triggers a decision: speech, text, scene events or a timer?
7. What should the AI know about the scene?
8. Is there a list of named objects?
9. How long may a reaction take?
10. Does a new command interrupt, queue or get ignored?
11. One character or several?

**Scene and ownership**

12. Is a NavMesh available?
13. Are obstacles box colliders or detailed meshes?
14. Who builds which part?

**If you don't have an answer yet, start with:** direct HTTP, the three actions below, new commands interrupt old ones, one character, and decisions only on events.

## 6. Suggestions for the AI part

**The LLM decides what to do. The motion code decides how, every frame.** A slow model then never freezes the character.

```
user or scene event -> Ollama -> check the reply -> run the action -> done / blocked / failed -> Ollama
```

Example reply from the model:

```json
{ "action": "walk_to", "target": "chair_1" }
```

- **Start with `walk_to`, `look_at` and `stop`.** Trigger them from buttons before connecting Ollama.
- **Use named targets only.** The LLM never gives coordinates or joint angles.
- **Fix the reply format** with a JSON schema in Ollama's `format` field, and use a low temperature.
- **Check every reply in Unity.** Reject unknown actions and targets.
- **Use a coroutine with a timeout.** Never wait in the frame loop, and drop replies that are older than the latest command.
- **Keep the prompt short:** posture, current action, last result, and the 5–10 nearest objects with distances.
- **Keep `stop` outside the LLM** so it always works at once.
- **Measure frame time while the model is answering.** If it drops, use a smaller model or a second PC.

**First milestone:** the user says "go to the chair". The character walks there around a table, looks at the user and reports `done`.

## 7. Future changes, in order

1. **Foot locking for turns.** Store the foot's world position at landing, hold it through stance, and blend out at the start of the swing. Force a step if the leg stretches or twists too far.
2. **Smoother starts and stops.** Finish the current step before standing still.
3. **Command layer.** One class that takes an action and target, runs it, and reports the result.
4. **Ollama connection.** Kept separate from the command layer, so the model can be swapped.
5. **Path planning.** NavMesh or hand-placed waypoints, with `ObstacleSteer` for local avoidance.
6. **Posture scoring.** Combine spine, knee and hip-slide cost, and switch only when the new posture is clearly better.
7. **Sit, reach and gestures,** once the first milestone works.
8. **Better foot contact.** Roll from heel to toe, and mirror it for walking backward.

Keep the README's limits throughout: Unity 2018.1, C# 4.0, one class per file, and no per-frame memory allocation.

## 8. How to merge

Open the [comparison with `main`](https://github.com/localcompany-maker/LCM/compare/main...fix/motion-math-v1), create a pull request and merge it once the Unity tests look good. To go back, use **Revert** on the merged pull request.

Related: [issue #1](https://github.com/localcompany-maker/LCM/issues/1) has the original questions and suggestions. This page replaces it as the main reference.
