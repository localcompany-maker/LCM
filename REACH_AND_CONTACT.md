# Reaching, leg length and touching surfaces

A guide for building these step by step. **Do the steps in order and stop at the first one that looks wrong.** That step is where the problem is.

The math is in `src/ReachMath.cs` and `src/GaitMath.cs`. It's tested outside Unity but **has not been run in Unity yet**. Steps 5 and 6 are concepts only; there is no code for them yet.

**The idea behind all of it:** choose where the contact point should be, let the body move into range, keep every joint within its limits, and only then let the springs pull.

## Tonight

| Step | Goal | Done when |
|---|---|---|
| 1 | Reach a ball at shoulder height | The hand touches it and the elbow stays bent |
| 2 | Lower the ball and add the lean | She bends from the hips; the arm never goes straight |
| 3 | Scale the walk to her legs | No tiptoeing, no permanently bent knees |
| 4 | One foot on a 15 cm box | The other foot stays on the floor |

Before you start, draw three markers: the **target**, where the **math** wants the hand, and where the **real hand** is.

- Target and math don't match: the problem is in the math or the offset.
- Math and real hand don't match: the problem is in the springs.

## Step 1: Ball at shoulder height

Start from the wall brace that already works. Replace the wall point with a ball, and turn the lean and grab off.

```csharp
float arm = upperArm + forearm;       // measure from the real joints
float comfort = 0.88f * arm;          // elbow stays slightly bent
float maxReach = 0.99f * arm;

float stand = ReachMath.StandDistance(comfort, wristTarget.y - shoulder.y);
// Walk until the shoulder is "stand" metres from the wrist target, measured along the floor.
```

| Shoulder to wrist | 0.45 m | 0.53 m | 0.62 m |
|---|---|---|---|
| Comfortable reach | 0.40 m | 0.47 m | 0.55 m |

Aim the **wrist** 8–10 cm short of the object, because the hand covers the rest. For an exact contact point on the palm:

```csharp
// Once, from the live pose:
Vector3 localOffset = Quaternion.Inverse(handRot) * (palmPoint - handPos);
// Then, with the FINAL clamped hand rotation:
Vector3 wristTarget = ReachMath.PositionForContact(contactPoint, finalHandRot, localOffset);
```

## Step 2: Lower the ball and lean

Lower the ball 10 cm at a time. At table height, 0.46 m below the shoulder, `StandDistance` gives only 0.10 m. She can't stand that close, so she has to lean.

```csharp
Quaternion hips = ReachMath.LeanToReach(hipPivot, shoulder, wristTarget, comfort, 0.65f, 35f);
chestPivot = hipPivot + hips * (chestPivot - hipPivot);
shoulder = hipPivot + hips * (shoulder - hipPivot);

Quaternion chest = ReachMath.LeanToReach(chestPivot, shoulder, wristTarget, comfort, 1f, 20f);
shoulder = chestPivot + chest * (shoulder - chestPivot);

Vector3 elbow;
bool inReach = ReachMath.SolveElbow(shoulder, ref wristTarget, elbowHint, upperArm, forearm, maxReach, out elbow);
// If inReach is false: step closer. Don't stretch the arm.
```

- Apply `hips` to the pelvis and everything above it, then `chest` to the chest and everything above that.
- Put the elbow hint below the shoulder and slightly outward.
- Start in this order, about 0.1 s apart: eyes, hips, chest, hand. Slow down at the end.
- Add objects to the side last, with a small chest turn.

| Looks like | Likely cause |
|---|---|
| Arm stretches or shakes | Target out of reach, or `inReach` ignored |
| Shoulder pops up | Hand pulled too hard, or the lean isn't applied |
| Elbow flips | Hint too close to the line from shoulder to wrist |
| Misses by several cm | Offset not rotated, or the rotation was clamped afterwards |

**Grabbing:** keep the springs on until the grab is confirmed, then fade them over 0.15 s with `HandoffWeights`. Measure closeness from the object's surface, not its centre.

## Step 3: Scale the walk to her legs

```csharp
gait.LegScale = (thigh + shin) / GaitMath.DefaultLegLength;    // once per character
float walkSpeed = 0.85f * Mathf.Sqrt(gait.LegScale);
```

| Thigh + shin | 0.70 m | 0.82 m | 0.95 m |
|---|---|---|---|
| Full stride | 0.77 m | 0.90 m | 1.04 m |
| Walking speed | 0.79 m/s | 0.85 m/s | 0.91 m/s |
| Hip joint above the ankle | 0.66 m | 0.77 m | 0.89 m |

`LegScale` already covers stride, step height, foot spacing, sway and bob. Also multiply these `FootLock` settings by it: `IdleStepDistance`, `MaxDistance` and `StepHeight`.

**Use the last row as her normal hip height while walking.** Too high looks like floating or tiptoeing. Too low looks like permanently bent knees.

## Step 4: Uneven ground

She hangs from strings, so the trick is to make the strings follow her legs. (This is called foot IK, or foot placement.)

1. Cast a ray down from above each foot to find the ground under it.
2. Pass each foot **its own** floor height: `floorY` in `EvaluateFootTarget`, and `plantedY = floorY + neutralFootLocal.y` in `FootLock`.
3. Limit the hip height by the planted feet:

```csharp
float maxLeg = 0.996f * (thigh + shin);
float limit = float.MaxValue;
if (leftLock.IsPlanted) limit = Mathf.Min(limit, ReachMath.MaxHipHeight(leftHipJoint, leftAnkle, maxLeg));
if (rightLock.IsPlanted) limit = Mathf.Min(limit, ReachMath.MaxHipHeight(rightHipJoint, rightAnkle, maxLeg));

float wanted = Mathf.Min(normalHipY, limit);
hipY = Mathf.Lerp(hipY, wanted, 1f - Mathf.Exp(-10f * dt));
```

4. Tilt each foot to the ground slope, up to about 30°.

Use the limit only as a **ceiling**. If the hips follow it all the time, they jump about 3 cm at every landing. `normalHipY` is the ankle height of the lower foot plus the last row of the table in step 3.

Get it right standing still first. Walking over uneven ground comes later.

## Step 5: Sitting on anything (concept)

She feels for surfaces instead of using marked points. Search once, just before she sits, and remember the result.

| Part | Search | Good surface | Fallback |
|---|---|---|---|
| Hips | Grid of rays from above | Fairly flat, 30–60 cm high, about 35 cm wide | Don't sit |
| Back | Backward from the chest | Upright, within 30 cm | Sit up straight |
| Hands | Down, beside each hip | 15–30 cm above the seat, within reach | Rest on her lap |
| Feet | Down | Flat, within leg reach | Hang relaxed |

- Use the middle value of several rays, so one bump doesn't matter.
- Bring the hand to 1–2 cm above the surface, then soften the spring and let it settle.
- Don't switch to another surface unless it's clearly better.
- **Colliders:** rays only see colliders. Pick a plugin option that builds the shape from several convex pieces. One convex shape fills the gap between the armrests, and then there is no seat to find.

## Step 6: Separate the pose from the physics (concept)

Calculate the clean pose on an invisible skeleton first, then let the ragdoll follow it. If the invisible skeleton looks right and the ragdoll doesn't, only the springs need work. [Hairibar.Ragdoll](https://github.com/hairibar/Hairibar.Ragdoll) is a good example to read.
