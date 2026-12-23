using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Limb helpers for arms and legs. One-shot arm reach: lean the torso only as far as needed, place the wrist so a contact point on the
    /// hand lands exactly on a capsule, and bend the elbow. Zero heap allocations; Unity 2018.1 / C# 4.0.
    /// Order: ClampRelative -> PositionForContact -> LeanToReach (hips, then chest) -> SolveElbow.
    /// </summary>
    public static class ReachMath
    {
        /// <summary>
        /// Point on the capsule surface nearest to "from", and the outward surface normal there.
        /// a and b are the ends of the inner segment (sphere centres), not the outer tips.
        /// </summary>
        public static void CapsuleSurfacePoint(
            Vector3 a, Vector3 b, float radius, Vector3 from, out Vector3 point, out Vector3 normal)
        {
            Vector3 ab = b - a;
            float lenSqr = ab.sqrMagnitude;
            float t = (lenSqr > 1e-8f) ? Mathf.Clamp01(Vector3.Dot(from - a, ab) / lenSqr) : 0f;
            Vector3 axisPoint = a + ab * t;
            normal = from - axisPoint;
            if (normal.sqrMagnitude < 1e-8f) normal = AnyPerpendicular(ab);
            normal = normal.normalized;
            point = axisPoint + normal * radius;
        }

        /// <summary>
        /// Body position that puts the contact point exactly on "contact".
        /// Pass the FINAL (clamped) rotation. localOffset = Inverse(rbRot) * (contactPos - rbPos).
        /// </summary>
        public static Vector3 PositionForContact(Vector3 contact, Quaternion finalRot, Vector3 localOffset)
        {
            return contact - finalRot * localOffset;
        }

        /// <summary>
        /// Limits a rotation relative to its parent, as swing and twist around the local bone axis.
        /// Unlike separate pitch/yaw/roll clamps this has no gimbal flips. Use the parent's rotation AFTER the lean.
        /// </summary>
        public static Quaternion ClampRelative(
            Quaternion rot, Quaternion parentRot, Quaternion restLocalRot, Vector3 localTwistAxis, float maxSwingDeg, float maxTwistDeg)
        {
            Quaternion rest = parentRot * restLocalRot;
            Quaternion rel = Quaternion.Inverse(rest) * rot;
            Vector3 axis = localTwistAxis.normalized;
            float along = rel.x * axis.x + rel.y * axis.y + rel.z * axis.z;
            float len = Mathf.Sqrt(along * along + rel.w * rel.w);
            Quaternion twist = (len > 1e-5f)
                ? new Quaternion(axis.x * along / len, axis.y * along / len, axis.z * along / len, rel.w / len)
                : Quaternion.identity;
            Quaternion swing = rel * Quaternion.Inverse(twist);
            return rest * ClampAngle(swing, maxSwingDeg) * ClampAngle(twist, maxTwistDeg);
        }

        /// <summary>
        /// Horizontal distance from shoulder to wrist target at which the arm is comfortable.
        /// 0 means the height difference alone is too big: she must lean or bend first.
        /// </summary>
        public static float StandDistance(float comfortReach, float heightDifference)
        {
            return Mathf.Sqrt(Mathf.Max(0f, comfortReach * comfortReach - heightDifference * heightDifference));
        }

        /// <summary>
        /// Highest world Y for a hip joint so the leg still reaches its foot. Take the lower result of all
        /// planted feet. maxLeg = about 0.996 * (thigh + shin), which leaves a 10 degree knee bend.
        /// </summary>
        public static float MaxHipHeight(Vector3 hipJoint, Vector3 ankle, float maxLeg)
        {
            float dx = hipJoint.x - ankle.x;
            float dz = hipJoint.z - ankle.z;
            return ankle.y + Mathf.Sqrt(Mathf.Max(0f, maxLeg * maxLeg - dx * dx - dz * dz));
        }

        /// <summary>
        /// Rotation about "pivot" that brings the shoulder to exactly "reach" metres from the wrist goal
        /// (law of cosines), times "share", limited to maxDeg. Identity when already within reach.
        /// </summary>
        public static Quaternion LeanToReach(
            Vector3 pivot, Vector3 shoulder, Vector3 wristGoal, float reach, float share, float maxDeg)
        {
            if ((wristGoal - shoulder).sqrMagnitude <= reach * reach) return Quaternion.identity;
            Vector3 r = shoulder - pivot;
            Vector3 g = wristGoal - pivot;
            float rl = r.magnitude;
            float gl = g.magnitude;
            Vector3 axis = Vector3.Cross(r, g);
            if (rl < 1e-4f || gl < 1e-4f || axis.sqrMagnitude < 1e-10f) return Quaternion.identity;

            float now = Mathf.Acos(Mathf.Clamp(Vector3.Dot(r, g) / (rl * gl), -1f, 1f));
            float need = Mathf.Acos(Mathf.Clamp((rl * rl + gl * gl - reach * reach) / (2f * rl * gl), -1f, 1f));
            float deg = Mathf.Clamp((now - need) * Mathf.Rad2Deg * share, 0f, maxDeg);
            return Quaternion.AngleAxis(deg, axis.normalized);
        }

        /// <summary>
        /// Two-bone elbow position. Returns false and pulls the wrist in if it is beyond maxReach.
        /// </summary>
        public static bool SolveElbow(
            Vector3 shoulder, ref Vector3 wrist, Vector3 elbowHint, float upperArm, float forearm, float maxReach, out Vector3 elbow)
        {
            Vector3 to = wrist - shoulder;
            float d = to.magnitude;
            Vector3 dir = (d > 1e-5f) ? to / d : Vector3.forward;
            float minReach = Mathf.Abs(upperArm - forearm) + 0.01f;
            float clamped = Mathf.Clamp(d, minReach, Mathf.Min(maxReach, upperArm + forearm));
            bool ok = Mathf.Abs(clamped - d) < 1e-4f;
            if (!ok) wrist = shoulder + dir * clamped;

            float x = (upperArm * upperArm - forearm * forearm + clamped * clamped) / (2f * clamped);
            float h = Mathf.Sqrt(Mathf.Max(0f, upperArm * upperArm - x * x));
            Vector3 hint = elbowHint - shoulder;
            Vector3 side = hint - dir * Vector3.Dot(hint, dir);
            if (side.sqrMagnitude < 1e-8f) side = AnyPerpendicular(dir);
            elbow = shoulder + dir * x + side.normalized * h;
            return ok;
        }

        /// <summary>
        /// Spring and damper multipliers after the grab is CONFIRMED. t = seconds since confirmation.
        /// The damper fades later than the spring, so leftover tension cannot kick the hand.
        /// </summary>
        public static void HandoffWeights(float t, float duration, out float spring, out float damper)
        {
            float u = t / Mathf.Max(0.01f, duration);
            spring = 1f - Smooth01(u);
            damper = 1f - Smooth01(u - 0.5f);
        }

        private static Quaternion ClampAngle(Quaternion q, float maxDeg)
        {
            if (q.w < 0f) q = new Quaternion(-q.x, -q.y, -q.z, -q.w);
            Vector3 v = new Vector3(q.x, q.y, q.z);
            float deg = 2f * Mathf.Atan2(v.magnitude, q.w) * Mathf.Rad2Deg;
            return (deg <= maxDeg) ? q : Quaternion.AngleAxis(maxDeg, v.normalized);
        }

        private static Vector3 AnyPerpendicular(Vector3 v)
        {
            Vector3 p = Vector3.Cross(v, Vector3.up);
            return (p.sqrMagnitude > 1e-8f) ? p : Vector3.Cross(v, Vector3.forward);
        }

        private static float Smooth01(float t)
        {
            t = Mathf.Clamp01(t);
            return t * t * (3f - 2f * t);
        }
    }
}
