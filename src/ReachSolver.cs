using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Skeleton-relative posture-viability and reach-envelope solver for humanoid rigs.
    /// Automatically scales for tall and petite proportions without over-stretching the spine or knees.
    /// Zero heap allocations per call; Unity 2018.1 / C# 4.0 compatible.
    /// </summary>
    public class ReachSolver
    {
        public const int PostureStanding = 0;
        public const int PostureSeated = 1;
        public const int PostureKneeling = 2;
        public const int PostureReclined = 3;

        // Comfortable knee flexion band for extended leg reach (prevents hyper-extension and cramping).
        public const float MinComfortKneeBendDeg = 15f;
        public const float MaxComfortKneeBendDeg = 25f;
        public const float MaxDeepKneeBendDeg = 115f;
        public const float MinComfortElbowBendDeg = 12f;

        // Live skeleton metrics (world-space vertical landmarks & bone segment lengths).
        private float _floorY;
        private float _pelvisY = 0.88f;
        private float _abdomen2Y = 1.09f;
        private float _chestY = 1.24f;
        private float _neckY = 1.42f;
        private float _headY = 1.54f;

        private float _thighLength = 0.42f;
        private float _shinLength = 0.40f;
        private float _upperArmLength = 0.28f;
        private float _forearmLength = 0.25f;
        private float _torsoLength = 0.54f;

        public float PelvisY { get { return _pelvisY; } }
        public float Abdomen2Y { get { return _abdomen2Y; } }
        public float ChestY { get { return _chestY; } }
        public float NeckY { get { return _neckY; } }

        /// <summary>
        /// Updates live skeleton landmarks from current rig bone positions.
        /// Call when rig proportions change or at posture transition boundaries.
        /// </summary>
        public void UpdateSkeletonMetrics(
            float floorY,
            Vector3 pelvisPos,
            Vector3 abdomen2Pos,
            Vector3 chestPos,
            Vector3 neckPos,
            Vector3 headPos,
            float thighLength,
            float shinLength,
            float upperArmLength,
            float forearmLength)
        {
            _floorY = floorY;
            _pelvisY = pelvisPos.y;
            _abdomen2Y = abdomen2Pos.y;
            _chestY = chestPos.y;
            _neckY = neckPos.y;
            _headY = headPos.y;

            _thighLength = Mathf.Max(0.20f, thighLength);
            _shinLength = Mathf.Max(0.20f, shinLength);
            _upperArmLength = Mathf.Max(0.15f, upperArmLength);
            _forearmLength = Mathf.Max(0.15f, forearmLength);
            _torsoLength = Mathf.Max(0.25f, _neckY - _pelvisY);
        }

        /// <summary>
        /// Computes law-of-cosines 2-bone distance for a given joint flexion angle in degrees.
        /// bendDeg = 0 is fully straight (a + b); bendDeg = 90 is a right angle.
        /// </summary>
        public static float TwoBoneReachForBend(float lenA, float lenB, float bendDeg)
        {
            float internalRad = (180f - Mathf.Clamp(bendDeg, 0f, 165f)) * Mathf.Deg2Rad;
            float distSqr = lenA * lenA + lenB * lenB - 2f * lenA * lenB * Mathf.Cos(internalRad);
            return Mathf.Sqrt(Mathf.Max(0.0001f, distSqr));
        }

        /// <summary>
        /// Computes the comfortable seated/reclined foot-reach envelope:
        /// - Vertical band sits between upper waist (abdomen2) and neck height.
        /// - Radial distance keeps knee flexion inside the natural 15-25 deg comfort band.
        /// </summary>
        public void ComputeComfortableFootEnvelope(
            out float minReachDist,
            out float maxReachDist,
            out float minTargetY,
            out float maxTargetY)
        {
            maxReachDist = TwoBoneReachForBend(_thighLength, _shinLength, MinComfortKneeBendDeg);
            minReachDist = TwoBoneReachForBend(_thighLength, _shinLength, MaxComfortKneeBendDeg);
            minTargetY = _abdomen2Y;
            maxTargetY = _neckY;
            if (maxTargetY < minTargetY + 0.05f)
            {
                maxTargetY = minTargetY + 0.25f;
            }
        }

        /// <summary>
        /// Evaluates whether a world-space foot target is viable in the given posture.
        /// In seated posture, hip height is anchored (spine barely moves vertically), so the target
        /// is clamped into the [abdomen2Y..neckY] band and a horizontal hip slide offset is computed
        /// to keep the knee within its comfortable 15-25 deg bend window.
        /// </summary>
        public bool EvaluateFootTargetViability(
            int posture,
            Vector3 hipPos,
            Vector3 forwardDir,
            Vector3 targetWorld,
            out Vector3 clampedTarget,
            out Vector3 recommendedHipSlide)
        {
            recommendedHipSlide = Vector3.zero;
            clampedTarget = targetWorld;

            if (posture != PostureSeated && posture != PostureReclined)
            {
                return false;
            }

            float minReach;
            float maxReach;
            float minY;
            float maxY;
            ComputeComfortableFootEnvelope(out minReach, out maxReach, out minY, out maxY);

            // Clamp vertical target into skeleton-relative [abdomen2Y .. neckY] band.
            bool inHeightBand = (targetWorld.y >= minY && targetWorld.y <= maxY);
            clampedTarget.y = Mathf.Clamp(targetWorld.y, minY, maxY);

            Vector3 toTarget = clampedTarget - hipPos;
            float dist = toTarget.magnitude;
            float midComfortReach = 0.5f * (minReach + maxReach);

            // Seated spine height is anchored; adjust horizontal hip distance to keep knee bend natural.
            Vector3 flatFwd = new Vector3(forwardDir.x, 0f, forwardDir.z);
            if (flatFwd.sqrMagnitude > 0.0001f) flatFwd.Normalize();
            else flatFwd = Vector3.forward;

            if (dist > maxReach)
            {
                float deficit = dist - midComfortReach;
                recommendedHipSlide = flatFwd * deficit;
                clampedTarget = hipPos + toTarget.normalized * maxReach;
                return false;
            }
            if (dist < minReach)
            {
                float excess = midComfortReach - dist;
                recommendedHipSlide = -flatFwd * excess;
                Vector3 dir = (dist > 0.001f) ? (toTarget / dist) : flatFwd;
                clampedTarget = hipPos + dir * minReach;
                return false;
            }

            return inHeightBand;
        }

        /// <summary>
        /// Evaluates hand reach from shoulder position while enforcing posture-specific spine limits.
        /// Seated posture allows minimal vertical spine excursion (<= 6% of torso length);
        /// standing/kneeling allow modest forward lean without over-stretching the rig.
        /// </summary>
        public bool EvaluateHandReach(
            int posture,
            Vector3 shoulderPos,
            Vector3 targetWorld,
            out float normalizedReach,
            out Vector3 clampedTarget)
        {
            float maxArmReach = TwoBoneReachForBend(_upperArmLength, _forearmLength, MinComfortElbowBendDeg);
            float spineAllowance = (posture == PostureSeated)
                ? (_torsoLength * 0.06f)
                : (_torsoLength * 0.22f);

            float verticalAllowance = (posture == PostureSeated)
                ? (_torsoLength * 0.06f)
                : (_torsoLength * 0.18f);

            float dy = targetWorld.y - shoulderPos.y;
            float maxDy = maxArmReach + verticalAllowance;

            Vector3 delta = targetWorld - shoulderPos;
            float dist = delta.magnitude;
            float totalReach = maxArmReach + spineAllowance;
            normalizedReach = dist / Mathf.Max(0.01f, totalReach);

            if (dist <= totalReach && Mathf.Abs(dy) <= maxDy)
            {
                clampedTarget = targetWorld;
                return true;
            }

            Vector3 dir = (dist > 0.001f) ? (delta / dist) : Vector3.forward;
            clampedTarget = shoulderPos + dir * Mathf.Min(dist, totalReach);
            clampedTarget.y = Mathf.Clamp(clampedTarget.y, shoulderPos.y - maxDy, shoulderPos.y + maxDy);
            return false;
        }

        /// <summary>
        /// Recommends a viable posture for a target height relative to floorY.
        /// Avoids forcing impossible spine stretches from a seated anchor.
        /// </summary>
        public int SelectViablePosture(float targetWorldY, bool useFeet)
        {
            float relY = targetWorldY - _floorY;
            float standingHeight = Mathf.Max(1.20f, _headY - _floorY);
            float normY = relY / standingHeight;

            if (useFeet)
            {
                if (normY >= 0.35f && normY <= 0.85f) return PostureSeated;
                if (normY >= 0.10f && normY < 0.35f) return PostureReclined;
                return -1;
            }

            if (normY >= 0.55f && normY <= 1.25f) return PostureStanding;
            if (normY >= 0.28f && normY < 0.55f) return PostureKneeling;
            if (normY >= 0.05f && normY < 0.28f) return PostureReclined;
            return -1;
        }
    }
}
