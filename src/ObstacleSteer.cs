using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Zero-GC 3-height obstacle probing, braking ramp, and wall-exit / tangent-escape steering.
    /// Uses preallocated RaycastHit[32] buffer and ~18.2 Hz scan throttling for 90 Hz VR budgets.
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
        private static readonly float[] ProbeRadii = new float[] { 0.16f, 0.20f, 0.20f };

        private readonly RaycastHit[] _hitBuf = new RaycastHit[32];

        private float _nextScanTime;
        private bool _cachedBlocked;
        private float _cachedBrakeScale = 1f;
        private bool _cachedHasSteer;
        private Vector3 _cachedSteerDir = Vector3.forward;
        private float _cachedDist = -1f;

        public void ResetCache()
        {
            _nextScanTime = 0f;
            _cachedBlocked = false;
            _cachedBrakeScale = 1f;
            _cachedHasSteer = false;
            _cachedSteerDir = Vector3.forward;
            _cachedDist = -1f;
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
            _cachedBlocked = false;
            _cachedBrakeScale = 1f;
            _cachedHasSteer = false;
            _cachedSteerDir = flatDesired;
            _cachedDist = -1f;

            Vector3 obsPoint;
            Vector3 obsNormal;
            float obsDist;
            Collider obsCol;

            if (ProbeForward3Height(rootPos, floorY, flatDesired, 1.15f, selfRoot, ignoreRoot, out obsPoint, out obsNormal, out obsDist, out obsCol))
            {
                Vector3 flatNorm = ComputeHorizontalOutwardNormal(rootPos, obsNormal, obsDist, obsCol);
                bool hasFlatNorm = (flatNorm.sqrMagnitude > 0.0001f);
                if (hasFlatNorm) flatNorm.Normalize();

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
                    if (enableAvoidance && hasFlatNorm && obsDist < ClosePeelThreshold)
                    {
                        Vector3 escapeDir;
                        if (TryCloseWallEscape(rootPos, floorY, flatDesired, flatNorm, selfRoot, ignoreRoot, out escapeDir))
                        {
                            _cachedSteerDir = escapeDir;
                            _cachedHasSteer = true;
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
                            _cachedBrakeScale = Mathf.Clamp01(
                                (obsDist - SafetyStopClearance) / (SafetyBrakeStartDist - SafetyStopClearance));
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
                Vector3 origin = new Vector3(rootPos.x, floorY + ProbeHeights[hIdx], rootPos.z);
                int hitCount = Physics.SphereCastNonAlloc(
                    origin, ProbeRadii[hIdx], dir, _hitBuf, maxRange, ~0, QueryTriggerInteraction.Ignore);

                for (int i = 0; i < hitCount; i++)
                {
                    RaycastHit h = _hitBuf[i];
                    Collider col = h.collider;
                    if (col == null || !col.enabled || col.isTrigger) continue;
                    if (h.normal.y > 0.65f && h.point.y < floorY + 0.15f) continue; // reject floor plane
                    if (h.distance <= 0.001f) continue;
                    if (IsChildOf(col.transform, selfRoot) || IsChildOf(col.transform, ignoreRoot)) continue;

                    if (h.distance < hitDist)
                    {
                        found = true;
                        hitDist = h.distance;
                        hitPoint = h.point;
                        hitNormal = h.normal;
                        bestCol = col;
                    }
                }
            }

            return found;
        }

        private static Vector3 ComputeHorizontalOutwardNormal(Vector3 rootPos, Vector3 rawNormal, float hitDist, Collider col)
        {
            Vector3 flatNorm = new Vector3(rawNormal.x, 0f, rawNormal.z);

            // For close / initial-overlap sphere hits (<= 0.10 m), Unity SphereCast may report a grazing
            // or inverted normal; compute outward horizontal normal from ClosestPoint / bounds.center.
            if (col != null && (hitDist <= CloseContactNormalThreshold || flatNorm.sqrMagnitude < 0.0001f))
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
