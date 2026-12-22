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
        }

        /// <summary>
        /// Throttled (~18.2 Hz) obstacle evaluation returning a steered direction, braking scale [0..1],
        /// and hard-block flag. Between scan ticks, returns cached steering state with zero PhysX calls.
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

            if (nowTime < _nextScanTime)
            {
                outDir = _cachedHasSteer ? _cachedSteerDir : flatDesired;
                outBrakeScale = _cachedBrakeScale;
                outBlocked = _cachedBlocked;
                outHitDist = _cachedDist;
                return;
            }

            _nextScanTime = nowTime + ObstacleScanInterval;
            bool hadSteer = _cachedHasSteer;
            Vector3 previousSteer = _cachedSteerDir;
            _cachedBlocked = false;
            _cachedBrakeScale = 1f;
            _cachedHasSteer = false;
            _cachedSteerDir = flatDesired;
            _cachedDist = -1f;

            Vector3 wallNormal = Vector3.zero;
            Vector3 obsPoint;
            Vector3 obsNormal;
            float obsDist;
            Collider obsCol;

            if (ProbeForward3Height(rootPos, floorY, flatDesired, ProbeRange, selfRoot, ignoreRoot, out obsPoint, out obsNormal, out obsDist, out obsCol))
            {
                Vector3 flatNorm = ComputeHorizontalOutwardNormal(rootPos, obsNormal, obsDist, obsCol);
                bool hasFlatNorm = (flatNorm.sqrMagnitude > 0.0001f);
                if (hasFlatNorm) flatNorm.Normalize();
                wallNormal = flatNorm;

                float intoDot = hasFlatNorm ? Vector3.Dot(flatDesired, flatNorm) : -1f;

                if (hasFlatNorm && intoDot >= WallExitDotThreshold)
                {
                    // Desired heading moves away from or parallel to the obstacle: never lock out.
                    if (obsDist < ClosePeelThreshold && intoDot < 0.25f)
                    {
                        Vector3 peel = flatDesired + flatNorm * 0.40f;
                        peel.y = 0f;
                        if (peel.sqrMagnitude > 0.0001f)
                        {
                            _cachedSteerDir = peel.normalized;
                            _cachedHasSteer = true;
                        }
                    }
                }
                else
                {
                    // Heading into the obstacle: try +tangent, -tangent, then outward normal if clipped close.
                    bool escaped = false;
                    bool boxedIn = false;
                    int obstacleHeight = _hitHeight;
                    if (enableAvoidance && hasFlatNorm && obsDist < ClosePeelThreshold)
                    {
                        Vector3 escapeDir;
                        if (TryCloseWallEscape(rootPos, floorY, flatDesired, flatNorm, selfRoot, ignoreRoot, out escapeDir))
                        {
                            _cachedSteerDir = escapeDir;
                            _cachedHasSteer = true;
                            escaped = true;
                        }
                        else
                        {
                            boxedIn = true; // every way out is blocked: skip the wider search
                        }
                    }

                    // Not touching yet: arc around the obstacle before braking to a stop.
                    if (!escaped && !boxedIn && enableAvoidance)
                    {
                        Vector3 steerDir;
                        float steerClear;
                        if (TryContextSteer(rootPos, floorY, flatDesired, flatNorm, hasFlatNorm, obsDist, obstacleHeight,
                            selfRoot, ignoreRoot, out steerDir, out steerClear))
                        {
                            _cachedSteerDir = steerDir;
                            _cachedHasSteer = true;
                            _cachedDist = obsDist;
                            // Slow to half speed near the obstacle to leave room to turn.
                            _cachedBrakeScale = BrakeRamp(steerClear) * Mathf.Lerp(0.5f, 1f, BrakeRamp(obsDist));
                            escaped = true;
                        }
                    }

                    if (!escaped)
                    {
                        _cachedDist = obsDist;
                        bool willBlock = (obsDist <= SafetyStopClearance + 0.03f)
                            || (obsDist <= SafetyStopClearance + 0.08f && currentForwardSpeed < 0.12f);

                        if (willBlock)
                        {
                            _cachedBlocked = true;
                            _cachedBrakeScale = 0f;
                        }
                        else if (obsDist < SafetyBrakeStartDist)
                        {
                            _cachedBrakeScale = BrakeRamp(obsDist);
                        }
                    }
                }
            }
            else if (nowTime > _keepSideUntil)
            {
                _lastSide = 0;
            }

            if (_cachedHasSteer)
            {
                _keepSideUntil = nowTime + SideMemorySeconds;
                if (hadSteer)
                {
                    Vector3 mixed = Vector3.Lerp(previousSteer, _cachedSteerDir, SteerSmoothing);
                    if (mixed.sqrMagnitude > 0.01f)
                    {
                        mixed.Normalize();
                        // Never let smoothing between left and right point into the wall.
                        float into = Vector3.Dot(mixed, wallNormal);
                        if (into >= WallExitDotThreshold || into >= Vector3.Dot(_cachedSteerDir, wallNormal))
                        {
                            _cachedSteerDir = mixed;
                        }
                    }
                }
            }

            outDir = _cachedHasSteer ? _cachedSteerDir : flatDesired;
            outBrakeScale = _cachedBrakeScale;
            outBlocked = _cachedBlocked;
            outHitDist = _cachedDist;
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
        /// Scores the desired heading and 8 headings around it by closeness to the goal times free
        /// distance, then bends the winner parallel to the wall as it gets near.
        /// Each heading is first checked only at the height where the obstacle was hit (a hip-only check
        /// would miss low tables). The best ones are then confirmed at the other two heights.
        /// Adds 10 to 14 sphere casts per scan, only while something is ahead.
        /// </summary>
        private bool TryContextSteer(
            Vector3 rootPos,
            float floorY,
            Vector3 desiredDir,
            Vector3 flatNorm,
            bool hasFlatNorm,
            float obsDist,
            int obstacleHeight,
            Transform selfRoot,
            Transform ignoreRoot,
            out Vector3 steerDir,
            out float steerClear)
        {
            steerDir = desiredDir;
            steerClear = obsDist;
            float straightScore = (obsDist > MinSlotClearance) ? SlotScore(1f, obsDist) : 0f;

            for (int i = 0; i < 8; i++)
            {
                _slotClear[i] = ProbeClearance(obstacleHeight, ProbeRange, rootPos, floorY,
                    SlotDir(desiredDir, i), selfRoot, ignoreRoot);
            }

            for (int attempt = 0; attempt < MaxConfirmedSlots; attempt++)
            {
                int best = -1;
                float bestScore = straightScore;
                for (int i = 0; i < 8; i++)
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
                if (best < 0) return straightScore > 0f;

                Vector3 dir = SlotDir(desiredDir, best);
                float clear = _slotClear[best];
                for (int h = 0; h < 3; h++)
                {
                    if (h != obstacleHeight) clear = ProbeClearance(h, clear, rootPos, floorY, dir, selfRoot, ignoreRoot);
                }
                if (clear <= MinSlotClearance)
                {
                    _slotClear[best] = 0f; // blocked at another height: try the next best
                    continue;
                }

                steerDir = dir;
                steerClear = clear;
                _lastSide = SlotSide(best);
                if (hasFlatNorm)
                {
                    float inward = Vector3.Dot(steerDir, flatNorm);
                    if (inward < 0f)
                    {
                        float keep = Mathf.Clamp01((obsDist - WallFollowDist) / WallFollowBlend);
                        Vector3 bent = steerDir - flatNorm * (inward * (1f - keep));
                        if (bent.sqrMagnitude > 0.0001f) steerDir = bent.normalized;
                    }
                }
                return true;
            }
            return straightScore > 0f;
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

        private bool TryCloseWallEscape(
            Vector3 rootPos,
            float floorY,
            Vector3 desiredDir,
            Vector3 flatNorm,
            Transform selfRoot,
            Transform ignoreRoot,
            out Vector3 escapeDir)
        {
            Vector3 tang = Vector3.ProjectOnPlane(desiredDir, flatNorm);
            tang.y = 0f;
            Vector3 tangDir = (tang.sqrMagnitude > 0.01f)
                ? tang.normalized
                : Vector3.Cross(Vector3.up, flatNorm).normalized;

            Vector3 esc1 = (tangDir + flatNorm * 0.55f).normalized;
            Vector3 esc2 = (-tangDir + flatNorm * 0.55f).normalized;

            Vector3 ep;
            Vector3 en;
            float ed;
            Collider ec;

            if (!ProbeForward3Height(rootPos, floorY, esc1, 0.70f, selfRoot, ignoreRoot, out ep, out en, out ed, out ec) || ed > 0.35f)
            {
                escapeDir = esc1;
                return true;
            }
            if (!ProbeForward3Height(rootPos, floorY, esc2, 0.70f, selfRoot, ignoreRoot, out ep, out en, out ed, out ec) || ed > 0.35f)
            {
                escapeDir = esc2;
                return true;
            }
            if (!ProbeForward3Height(rootPos, floorY, flatNorm, 0.70f, selfRoot, ignoreRoot, out ep, out en, out ed, out ec) || ed > 0.35f)
            {
                escapeDir = flatNorm;
                return true;
            }

            escapeDir = desiredDir;
            return false;
        }

        private static bool IsChildOf(Transform candidate, Transform root)
        {
            if (candidate == null || root == null) return false;
            return candidate == root || candidate.IsChildOf(root);
        }
    }
}
