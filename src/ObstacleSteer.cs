using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Zero-GC 3-height obstacle probing, context steering, braking ramp, and wall-exit / tangent-escape.
    /// Uses preallocated RaycastHit[128] buffer and ~18.2 Hz scan throttling for 90 Hz VR budgets.
    /// Unity 2018.1 / C# 4.0 compatible.
    /// </summary>
    public class ObstacleSteer
    {
        public const float ObstacleScanInterval = 0.055f; // ~18.2 Hz
        public const float SafetyBrakeStartDist = 0.90f;
        public const float SafetyStopClearance = 0.45f;
        public const float CloseContactNormalThreshold = 0.10f;
        public const float ClosePeelThreshold = 0.25f;
        public const float WallExitDotThreshold = -0.15f;

        private static readonly float[] ProbeHeights = new float[] { 0.45f, 0.95f, 1.35f }; // shin, hip, chest
        private static readonly float[] ProbeRadii = new float[] { 0.24f, 0.27f, 0.27f };

        private const float ProbeRange = 1.15f;
        private const float MinSlotClearance = SafetyStopClearance + 0.10f;
        private const float WallFollowDist = 0.30f;   // inward motion fades to zero at this distance
        private const float WallFollowBlend = 0.40f;
        private const float SameSideBonus = 0.50f;    // commit to one side; tuned over random rooms
        private const float SideMemorySeconds = 0.40f; // keep the chosen side this long after the way clears
        private const int MaxConfirmedSlots = 3;
        private const float SteerSmoothing = 0.35f;     // share of the new direction taken per scan
        private static readonly float[] SlotAngles = new float[] { 25f, 50f, 75f, 105f };

        private readonly RaycastHit[] _hitBuf = new RaycastHit[128];

        // Layers treated as obstacles. Excluding character layers saves time and buffer space.
        public int ObstacleLayers = ~0;

        // How far to walk without getting closer to the goal before reporting blocked, in metres.
        // Counted only while an obstacle is in the way. Raise it to allow longer ways around.
        public float MaxDetour = 3.5f;

        // Sphere casts made by the latest EvaluateSteering call (never more than 4), for profiling.
        public int LastCastCount { get { return _castCount; } }

        // True once MaxDetour is used up. Clears when the goal direction changes, the way clears, or on ResetCache.
        public bool DetourExhausted { get { return _detourSpent; } }

        private const int StageIdle = 0;
        private const int StageEscape = 1;
        private const int StageSlots = 2;
        private const int StageConfirm = 3;
        private const int SlotsPerFrame = 4;
        private const float NewGoalDot = 0.94f; // about 20 degrees

        private int _stage;
        private int _step;
        private Vector3 _scanDesired;
        private Vector3 _scanNorm;
        private bool _scanHasNorm;
        private float _scanDist;
        private int _scanHeight;
        private int _castCount;

        private float _detour;
        private bool _detourSpent;
        private bool _hasLastPos;
        private Vector3 _lastPos;
        private Vector3 _spentDir;

        private readonly float[] _slotClear = new float[8];
        private Transform _secondaryIgnoreRoot; // set only during the overload below
        private float _nextScanTime;
        private float _keepSideUntil;
        private int _hitHeight; // probe height index of the nearest hit
        private bool _cachedBlocked;
        private float _cachedBrakeScale = 1f;
        private bool _cachedHasSteer;
        private Vector3 _cachedSteerDir = Vector3.forward;
        private float _cachedDist = -1f;
        private int _lastSide; // -1 left, +1 right, 0 none

        public void ResetCache()
        {
            _nextScanTime = 0f;
            _cachedBlocked = false;
            _cachedBrakeScale = 1f;
            _cachedHasSteer = false;
            _cachedSteerDir = Vector3.forward;
            _cachedDist = -1f;
            _lastSide = 0;
            _keepSideUntil = 0f;
            _stage = StageIdle;
            _step = 0;
            _detour = 0f;
            _detourSpent = false;
            _hasLastPos = false;
        }

        /// <summary>
        /// Obstacle evaluation returning a steered direction, braking scale [0..1] and hard-block flag.
        /// Call every frame. A scan starts every 0.055 s and is spread over several calls (at most 4 sphere
        /// casts each); until it finishes, the previous result is returned.
        /// Call ResetCache when a new movement command starts.
        /// </summary>
        public void EvaluateSteering(
            float nowTime,
            Vector3 rootPos,
            float floorY,
            Vector3 desiredDir,
            float currentForwardSpeed,
            bool enableAvoidance,
            Transform selfRoot,
            Transform ignoreRoot,
            out Vector3 outDir,
            out float outBrakeScale,
            out bool outBlocked,
            out float outHitDist)
        {
            Vector3 flatDesired = new Vector3(desiredDir.x, 0f, desiredDir.z);
            if (flatDesired.sqrMagnitude <= 1e-6f)
            {
                outDir = Vector3.forward;
                outBrakeScale = 1f;
                outBlocked = false;
                outHitDist = -1f;
                return;
            }
            flatDesired.Normalize();

            _castCount = 0;
            if (_stage != StageIdle)
            {
                ContinueScan(nowTime, rootPos, floorY, currentForwardSpeed, selfRoot, ignoreRoot);
            }
            else if (nowTime >= _nextScanTime)
            {
                _nextScanTime = nowTime + ObstacleScanInterval;
                StartScan(nowTime, rootPos, floorY, flatDesired, currentForwardSpeed, enableAvoidance, selfRoot, ignoreRoot);
            }

            outDir = _cachedHasSteer ? _cachedSteerDir : flatDesired;
            outBrakeScale = _cachedBrakeScale;
            outBlocked = _cachedBlocked;
            outHitDist = _cachedDist;
        }

        private void StartScan(
            float nowTime, Vector3 rootPos, float floorY, Vector3 desired, float speed, bool enableAvoidance,
            Transform selfRoot, Transform ignoreRoot)
        {
            Vector3 moved = _hasLastPos ? rootPos - _lastPos : Vector3.zero;
            moved.y = 0f;
            _lastPos = rootPos;
            _hasLastPos = true;

            Vector3 obsPoint;
            Vector3 obsNormal;
            float obsDist;
            Collider obsCol;
            if (!ProbeForward3Height(rootPos, floorY, desired, ProbeRange, selfRoot, ignoreRoot, out obsPoint, out obsNormal, out obsDist, out obsCol))
            {
                if (nowTime > _keepSideUntil)
                {
                    _lastSide = 0;
                    _detour = 0f;
                    _detourSpent = false;
                }
                FinishScan(nowTime, false, desired, 1f, false, -1f);
                return;
            }

            _scanDesired = desired;
            _scanDist = obsDist;
            _scanHeight = _hitHeight;
            _scanNorm = ComputeHorizontalOutwardNormal(rootPos, obsNormal, obsDist, obsCol);
            _scanHasNorm = _scanNorm.sqrMagnitude > 0.0001f;
            if (_scanHasNorm) _scanNorm.Normalize();

            float intoDot = _scanHasNorm ? Vector3.Dot(desired, _scanNorm) : -1f;
            if (_scanHasNorm && intoDot >= WallExitDotThreshold)
            {
                // Desired heading moves away from or parallel to the obstacle: never lock out.
                Vector3 peel = desired + _scanNorm * 0.40f;
                bool usePeel = obsDist < ClosePeelThreshold && intoDot < 0.25f && peel.sqrMagnitude > 0.0001f;
                FinishScan(nowTime, usePeel, usePeel ? peel.normalized : desired, 1f, false, -1f);
                return;
            }

            // Distance walked minus progress toward the goal, while something is in the way.
            _detour = Mathf.Max(0f, _detour + moved.magnitude - Vector3.Dot(moved, desired));
            if (_detourSpent && Vector3.Dot(desired, _spentDir) < NewGoalDot)
            {
                _detourSpent = false;
                _detour = 0f;
            }
            if (!_detourSpent && _detour > MaxDetour)
            {
                _detourSpent = true;
                _spentDir = desired;
            }
            if (_detourSpent)
            {
                FinishScan(nowTime, false, desired, 0f, true, obsDist);
                return;
            }

            if (!enableAvoidance)
            {
                FinishBraking(nowTime, speed);
                return;
            }
            _step = 0;
            _stage = (_scanHasNorm && obsDist < ClosePeelThreshold) ? StageEscape : StageSlots;
        }

        /// <summary>
        /// One slice of a running scan: one escape direction, 4 headings, or one confirmation.
        /// </summary>
        private void ContinueScan(
            float nowTime, Vector3 rootPos, float floorY, float speed, Transform selfRoot, Transform ignoreRoot)
        {
            if (_stage == StageEscape)
            {
                // Clipped close: try both tangents, then straight out.
                Vector3 dir = EscapeDir(_step);
                Vector3 ep;
                Vector3 en;
                float ed;
                Collider ec;
                if (!ProbeForward3Height(rootPos, floorY, dir, 0.70f, selfRoot, ignoreRoot, out ep, out en, out ed, out ec) || ed > 0.35f)
                {
                    FinishScan(nowTime, true, dir, 1f, false, -1f);
                }
                else if (++_step >= 3)
                {
                    FinishBraking(nowTime, speed); // every way out is blocked
                }
                return;
            }

            if (_stage == StageSlots)
            {
                // Check each heading only at the height where the obstacle was hit. A hip-only check
                // would miss low tables. The best headings are then confirmed at the other two heights.
                int end = _step + SlotsPerFrame;
                for (; _step < end; _step++)
                {
                    _slotClear[_step] = ProbeClearance(_scanHeight, ProbeRange, rootPos, floorY,
                        SlotDir(_scanDesired, _step), selfRoot, ignoreRoot);
                }
                if (_step >= _slotClear.Length)
                {
                    _stage = StageConfirm;
                    _step = 0;
                }
                return;
            }

            float straightScore = (_scanDist > MinSlotClearance) ? SlotScore(1f, _scanDist) : 0f;
            int best = PickSlot(straightScore);
            if (best >= 0)
            {
                Vector3 dir = SlotDir(_scanDesired, best);
                float clear = _slotClear[best];
                for (int h = 0; h < 3; h++)
                {
                    if (h != _scanHeight) clear = ProbeClearance(h, clear, rootPos, floorY, dir, selfRoot, ignoreRoot);
                }
                if (clear > MinSlotClearance)
                {
                    _lastSide = SlotSide(best);
                    FinishSteer(nowTime, BendAlongWall(dir), clear);
                    return;
                }
                _slotClear[best] = 0f; // blocked at another height: try the next best
                if (++_step < MaxConfirmedSlots) return;
            }

            if (straightScore > 0f) FinishSteer(nowTime, _scanDesired, _scanDist);
            else FinishBraking(nowTime, speed);
        }

        private void FinishSteer(float nowTime, Vector3 dir, float clear)
        {
            // Slow to half speed near the obstacle to leave room to turn.
            float brake = BrakeRamp(clear) * Mathf.Lerp(0.5f, 1f, BrakeRamp(_scanDist));
            FinishScan(nowTime, true, dir, brake, false, _scanDist);
        }

        private void FinishBraking(float nowTime, float speed)
        {
            bool block = (_scanDist <= SafetyStopClearance + 0.03f)
                || (_scanDist <= SafetyStopClearance + 0.08f && speed < 0.12f);
            FinishScan(nowTime, false, _scanDesired, block ? 0f : BrakeRamp(_scanDist), block, _scanDist);
        }

        private void FinishScan(float nowTime, bool hasSteer, Vector3 dir, float brake, bool blocked, float dist)
        {
            if (hasSteer)
            {
                _keepSideUntil = nowTime + SideMemorySeconds;
                if (_cachedHasSteer)
                {
                    Vector3 mixed = Vector3.Lerp(_cachedSteerDir, dir, SteerSmoothing);
                    if (mixed.sqrMagnitude > 0.01f)
                    {
                        mixed.Normalize();
                        // Never let smoothing between left and right point into the wall.
                        float into = _scanHasNorm ? Vector3.Dot(mixed, _scanNorm) : 0f;
                        if (into >= WallExitDotThreshold || into >= Vector3.Dot(dir, _scanNorm)) dir = mixed;
                    }
                }
            }
            _cachedHasSteer = hasSteer;
            _cachedSteerDir = dir;
            _cachedBrakeScale = brake;
            _cachedBlocked = blocked;
            _cachedDist = dist;
            _stage = StageIdle;
        }

        /// <summary>
        /// Same, but also ignores secondaryIgnoreRoot (for example the seat the character just left).
        /// Pass null when it is no longer needed.
        /// </summary>
        public void EvaluateSteering(
            float nowTime,
            Vector3 rootPos,
            float floorY,
            Vector3 desiredDir,
            float currentForwardSpeed,
            bool enableAvoidance,
            Transform selfRoot,
            Transform ignoreRoot,
            Transform secondaryIgnoreRoot,
            out Vector3 outDir,
            out float outBrakeScale,
            out bool outBlocked,
            out float outHitDist)
        {
            _secondaryIgnoreRoot = secondaryIgnoreRoot;
            EvaluateSteering(nowTime, rootPos, floorY, desiredDir, currentForwardSpeed, enableAvoidance,
                selfRoot, ignoreRoot, out outDir, out outBrakeScale, out outBlocked, out outHitDist);
            _secondaryIgnoreRoot = null;
        }

        /// <summary>
        /// Zero-GC 3-height SphereCastNonAlloc forward probe (shin, hip, chest).
        /// Rejects floor plane hits and self/ignored collider hierarchies.
        /// </summary>
        public bool ProbeForward3Height(
            Vector3 rootPos,
            float floorY,
            Vector3 moveDir,
            float maxRange,
            Transform selfRoot,
            Transform ignoreRoot,
            out Vector3 hitPoint,
            out Vector3 hitNormal,
            out float hitDist,
            out Collider bestCol)
        {
            hitPoint = Vector3.zero;
            hitNormal = Vector3.zero;
            hitDist = float.MaxValue;
            bestCol = null;

            Vector3 dir = new Vector3(moveDir.x, 0f, moveDir.z);
            if (dir.sqrMagnitude < 0.0001f) return false;
            dir.Normalize();

            bool found = false;
            for (int hIdx = 0; hIdx < 3; hIdx++)
            {
                if (ProbeHeight(hIdx, rootPos, floorY, dir, maxRange, selfRoot, ignoreRoot,
                    ref hitPoint, ref hitNormal, ref hitDist, ref bestCol))
                {
                    found = true;
                    _hitHeight = hIdx;
                }
            }
            return found;
        }

        /// <summary>
        /// One sphere cast. Updates the outputs and returns true only if it finds a hit nearer than hitDist.
        /// </summary>
        private bool ProbeHeight(
            int hIdx,
            Vector3 rootPos,
            float floorY,
            Vector3 dir,
            float maxRange,
            Transform selfRoot,
            Transform ignoreRoot,
            ref Vector3 hitPoint,
            ref Vector3 hitNormal,
            ref float hitDist,
            ref Collider bestCol)
        {
            bool found = false;
            _castCount++;
            Vector3 origin = new Vector3(rootPos.x, floorY + ProbeHeights[hIdx], rootPos.z);
            int hitCount = Physics.SphereCastNonAlloc(
                origin, ProbeRadii[hIdx], dir, _hitBuf, maxRange, ObstacleLayers, QueryTriggerInteraction.Ignore);

            for (int i = 0; i < hitCount; i++)
            {
                RaycastHit h = _hitBuf[i];
                if (h.distance >= hitDist) continue;
                Collider col = h.collider;
                if (col == null || !col.enabled || col.isTrigger) continue;
                if (h.normal.y > 0.65f && h.point.y < floorY + 0.15f) continue; // reject floor plane
                if (IsChildOf(col.transform, selfRoot) || IsChildOf(col.transform, ignoreRoot)
                    || IsChildOf(col.transform, _secondaryIgnoreRoot)) continue;

                Vector3 normal = h.normal;
                Vector3 point = h.point;
                float dist = h.distance;
                if (dist <= 0.001f)
                {
                    // Already overlapping: Unity reports distance 0 with no usable point or normal.
                    // Count it only when moving further in, so the character can always back out.
                    if (!IsMovingIntoOverlap(origin, dir, ProbeRadii[hIdx], col, out normal)) continue;
                    point = origin;
                    dist = 0f;
                }

                found = true;
                hitDist = dist;
                hitPoint = point;
                hitNormal = normal;
                bestCol = col;
            }
            return found;
        }

        private static Vector3 ComputeHorizontalOutwardNormal(Vector3 rootPos, Vector3 rawNormal, float hitDist, Collider col)
        {
            Vector3 flatNorm = new Vector3(rawNormal.x, 0f, rawNormal.z);

            // For close / initial-overlap sphere hits (<= 0.10 m), Unity SphereCast may report a grazing
            // or inverted normal; compute outward horizontal normal from ClosestPoint / bounds.center.
            if (col != null && hitDist > 0f && SupportsClosestPoint(col)
                && (hitDist <= CloseContactNormalThreshold || flatNorm.sqrMagnitude < 0.0001f))
            {
                Bounds b = col.bounds;
                Vector3 samplePt = new Vector3(rootPos.x, b.center.y, rootPos.z);
                Vector3 refPt = col.ClosestPoint(samplePt);
                Vector3 outFromCol = new Vector3(rootPos.x - refPt.x, 0f, rootPos.z - refPt.z);
                if (outFromCol.sqrMagnitude < 0.0001f)
                {
                    outFromCol = new Vector3(rootPos.x - b.center.x, 0f, rootPos.z - b.center.z);
                }
                if (outFromCol.sqrMagnitude > 0.0001f)
                {
                    return outFromCol.normalized;
                }
            }
            return flatNorm;
        }

        private static float BrakeRamp(float dist)
        {
            return Mathf.Clamp01((dist - SafetyStopClearance) / (SafetyBrakeStartDist - SafetyStopClearance));
        }

        /// <summary>
        /// Collider.ClosestPoint supports only box, sphere, capsule and convex mesh colliders. On others
        /// Unity logs an error (which allocates) and returns the input point.
        /// </summary>
        private static bool SupportsClosestPoint(Collider col)
        {
            if (col is BoxCollider || col is SphereCollider || col is CapsuleCollider) return true;
            MeshCollider mesh = col as MeshCollider;
            return mesh != null && mesh.convex;
        }

        private static bool IsMovingIntoOverlap(Vector3 origin, Vector3 dir, float radius, Collider col, out Vector3 outward)
        {
            outward = Vector3.zero;
            if (SupportsClosestPoint(col))
            {
                Vector3 refPt = col.ClosestPoint(origin);
                outward = new Vector3(origin.x - refPt.x, 0f, origin.z - refPt.z);
                if (outward.sqrMagnitude < 1e-6f)
                {
                    // Probe centre is inside the collider.
                    Vector3 centre = col.bounds.center;
                    outward = new Vector3(origin.x - centre.x, 0f, origin.z - centre.z);
                }
            }
            else
            {
                // Non-convex mesh or terrain: look for a surface ahead, through the centre and near the
                // sphere's sides, top and bottom so offset edges and corners are not missed.
                // (collider.bounds cannot be used here: a room mesh contains the character.)
                Vector3 right = new Vector3(dir.z, 0f, -dir.x);
                float off = radius * 0.7f;
                return RayMovesInto(col, origin, dir, radius, ref outward)
                    || RayMovesInto(col, origin + right * off, dir, radius, ref outward)
                    || RayMovesInto(col, origin - right * off, dir, radius, ref outward)
                    || RayMovesInto(col, origin - Vector3.up * off, dir, radius, ref outward)
                    || RayMovesInto(col, origin + Vector3.up * off, dir, radius, ref outward);
            }

            if (outward.sqrMagnitude < 1e-6f)
            {
                outward = -dir;
                return true;
            }
            outward.Normalize();
            return Vector3.Dot(dir, outward) < WallExitDotThreshold;
        }

        private static bool RayMovesInto(Collider col, Vector3 from, Vector3 dir, float radius, ref Vector3 outward)
        {
            RaycastHit ahead;
            if (!col.Raycast(new Ray(from, dir), out ahead, radius * 2f)) return false;
            Vector3 flat = new Vector3(ahead.normal.x, 0f, ahead.normal.z);
            outward = (flat.sqrMagnitude > 1e-6f) ? flat.normalized : -dir;
            return Vector3.Dot(dir, outward) < WallExitDotThreshold;
        }

        /// <summary>
        /// Best heading by closeness to the goal times free distance, or -1 if straight ahead is better.
        /// </summary>
        private int PickSlot(float straightScore)
        {
            int best = -1;
            float bestScore = straightScore;
            for (int i = 0; i < _slotClear.Length; i++)
            {
                if (_slotClear[i] <= MinSlotClearance) continue;
                float score = SlotScore(Mathf.Cos(SlotAngles[i / 2] * Mathf.Deg2Rad), _slotClear[i]);
                if (SlotSide(i) == _lastSide) score += SameSideBonus;
                if (score > bestScore)
                {
                    bestScore = score;
                    best = i;
                }
            }
            return best;
        }

        // Turns a heading parallel to the wall as the wall gets near.
        private Vector3 BendAlongWall(Vector3 dir)
        {
            if (!_scanHasNorm) return dir;
            float inward = Vector3.Dot(dir, _scanNorm);
            if (inward >= 0f) return dir;
            float keep = Mathf.Clamp01((_scanDist - WallFollowDist) / WallFollowBlend);
            Vector3 bent = dir - _scanNorm * (inward * (1f - keep));
            return (bent.sqrMagnitude > 0.0001f) ? bent.normalized : dir;
        }

        private Vector3 EscapeDir(int step)
        {
            if (step == 2) return _scanNorm;
            Vector3 tang = Vector3.ProjectOnPlane(_scanDesired, _scanNorm);
            tang.y = 0f;
            tang = (tang.sqrMagnitude > 0.01f) ? tang.normalized : Vector3.Cross(Vector3.up, _scanNorm).normalized;
            if (step == 1) tang = -tang;
            return (tang + _scanNorm * 0.55f).normalized;
        }

        // Slots alternate left, right, outward from the goal direction.
        private static int SlotSide(int slot)
        {
            return (slot % 2 == 0) ? -1 : 1;
        }

        private static Vector3 SlotDir(Vector3 desiredDir, int slot)
        {
            float rad = SlotAngles[slot / 2] * Mathf.Deg2Rad;
            float cos = Mathf.Cos(rad);
            float sin = Mathf.Sin(rad) * SlotSide(slot);
            return new Vector3(desiredDir.x * cos + desiredDir.z * sin, 0f, desiredDir.z * cos - desiredDir.x * sin);
        }

        private static float SlotScore(float cosToGoal, float clear)
        {
            float free = Mathf.Clamp01((clear - SafetyStopClearance) / (ProbeRange - SafetyStopClearance));
            return (0.5f + 0.5f * cosToGoal) * free;
        }

        private float ProbeClearance(
            int hIdx, float range, Vector3 rootPos, float floorY, Vector3 dir, Transform selfRoot, Transform ignoreRoot)
        {
            Vector3 p = Vector3.zero;
            Vector3 n = Vector3.zero;
            float d = float.MaxValue;
            Collider c = null;
            return ProbeHeight(hIdx, rootPos, floorY, dir, range, selfRoot, ignoreRoot, ref p, ref n, ref d, ref c)
                ? d : range;
        }

        private static bool IsChildOf(Transform candidate, Transform root)
        {
            if (candidate == null || root == null) return false;
            return candidate == root || candidate.IsChildOf(root);
        }
    }
}
