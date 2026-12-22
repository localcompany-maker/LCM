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

        // Posture-independent proportions, refreshed only while the torso is upright.
        private int _currentPosture = -1; // -1 = not told, inferred from hip height
        private float _heightPerLegLength = 1.878f;
        private float _pelvisToAbdomen2 = 0.21f;
        private float _pelvisToNeck = 0.54f;

        public float PelvisY { get { return _pelvisY; } }
        public float Abdomen2Y { get { return _abdomen2Y; } }
        public float ChestY { get { return _chestY; } }
        public float NeckY { get { return _neckY; } }

        /// <summary>
        /// Updates live skeleton landmarks from current rig bone positions.
        /// Call when rig proportions change or at posture transition boundaries.
        /// Prefer the overload that takes the current posture; this one infers standing from hip height.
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
            UpdateSkeletonMetrics(floorY, pelvisPos, abdomen2Pos, chestPos, neckPos, headPos,
                thighLength, shinLength, upperArmLength, forearmLength, -1);
        }

        /// <summary>
        /// Same, with the posture the character is in now (PostureStanding, PostureSeated, ...).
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
            float forearmLength,
            int currentPosture)
        {
            _currentPosture = currentPosture;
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

            bool standing = IsStanding();
            if (standing)
            {
                _heightPerLegLength = (_headY - _floorY) / (_thighLength + _shinLength);
            }
            if (standing || currentPosture == PostureSeated)
            {
                _pelvisToAbdomen2 = _abdomen2Y - _pelvisY;
                _pelvisToNeck = _neckY - _pelvisY;
            }
            _torsoLength = Mathf.Max(0.25f, _pelvisToNeck);
        }

        private bool IsStanding()
        {
            if (_currentPosture >= 0) return _currentPosture == PostureStanding;
            return _pelvisY - _floorY > 0.85f * (_thighLength + _shinLength);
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
        /// Viable means inside the [abdomen2Y..neckY] band with knee bend between 15 and 115 deg.
        /// The 15-25 deg window is only about 1 cm deep, so it is a preference, not a pass/fail test:
        /// recommendedHipSlide is the horizontal hip move that reaches it, and can be non-zero
        /// even when this returns true. It is zero inside the window and grows continuously outside it.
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
            float deepReach = TwoBoneReachForBend(_thighLength, _shinLength, MaxDeepKneeBendDeg);

            // Seated spine height is anchored; adjust horizontal hip distance to keep knee bend natural.
            Vector3 flatFwd = new Vector3(forwardDir.x, 0f, forwardDir.z);
            if (flatFwd.sqrMagnitude > 0.0001f) flatFwd.Normalize();
            else flatFwd = Vector3.forward;

            // Exact slide s along flatFwd so that |toTarget - s * flatFwd| equals the nearest comfortable reach.
            float goal = Mathf.Clamp(dist, minReach, maxReach);
            if (goal != dist)
            {
                float along = Vector3.Dot(toTarget, flatFwd);
                float disc = along * along - (dist * dist - goal * goal);
                float root = Mathf.Sqrt(Mathf.Max(0f, disc));
                // Of the two solutions, take the shorter slide (matters when the target is behind the hip).
                recommendedHipSlide = flatFwd * ((along >= 0f) ? along - root : along + root);
            }

            if (dist > maxReach || dist < deepReach)
            {
                clampedTarget = ClampReachKeepingHeight(
                    hipPos, toTarget, flatFwd, (dist > maxReach) ? maxReach : deepReach);
                return false;
            }

            return inHeightBand;
        }

        /// <summary>
        /// Moves a target horizontally onto the given reach radius, so clamping keeps its height.
        /// </summary>
        private static Vector3 ClampReachKeepingHeight(Vector3 hipPos, Vector3 toTarget, Vector3 flatFwd, float reach)
        {
            float dy = Mathf.Clamp(toTarget.y, -reach, reach);
            Vector3 flat = new Vector3(toTarget.x, 0f, toTarget.z);
            Vector3 dir = (flat.sqrMagnitude > 1e-6f) ? flat.normalized : flatFwd;
            Vector3 result = hipPos + dir * Mathf.Sqrt(Mathf.Max(0f, reach * reach - dy * dy));
            result.y = hipPos.y + dy;
            return result;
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
        /// Foot height band the character has once seated. When seated this is the live band used by
        /// EvaluateFootTargetViability. Otherwise it is estimated for a normal chair from the upright torso.
        /// </summary>
        public void EstimateSeatedFootBand(out float minY, out float maxY)
        {
            float minReach;
            float maxReach;
            ComputeComfortableFootEnvelope(out minReach, out maxReach, out minY, out maxY);

            bool useLive = (_currentPosture >= 0) ? (_currentPosture == PostureSeated) : !IsStanding();
            if (!useLive)
            {
                float seatedPelvisY = _floorY + _shinLength * 1.2f;
                minY = seatedPelvisY + _pelvisToAbdomen2;
                maxY = seatedPelvisY + Mathf.Max(_pelvisToNeck, _pelvisToAbdomen2 + 0.05f);
            }
        }

        /// <summary>
        /// Recommends a viable posture for a target height relative to floorY.
        /// Avoids forcing impossible spine stretches from a seated anchor.
        /// </summary>
        public int SelectViablePosture(float targetWorldY, bool useFeet)
        {
            float relY = targetWorldY - _floorY;
            float standingHeight = Mathf.Max(1.20f, _heightPerLegLength * (_thighLength + _shinLength));
            float normY = relY / standingHeight;

            if (useFeet)
            {
                float minY;
                float maxY;
                EstimateSeatedFootBand(out minY, out maxY);
                if (targetWorldY >= minY && targetWorldY <= maxY) return PostureSeated;
                if (normY >= 0.10f && targetWorldY < minY) return PostureReclined;
                return -1;
            }

            if (normY >= 0.55f && normY <= 1.25f) return PostureStanding;
            if (normY >= 0.28f && normY < 0.55f) return PostureKneeling;
            if (normY >= 0.05f && normY < 0.28f) return PostureReclined;
            return -1;
        }
    }
}
