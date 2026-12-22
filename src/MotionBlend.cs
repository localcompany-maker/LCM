using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Frame-rate-independent controller smoothing, velocity clamping, and safe quaternion math.
    /// Zero heap allocations per call; Unity 2018.1 / C# 4.0 compatible.
    /// </summary>
    public class MotionBlend
    {
        public const float DefaultMaxCoreSpeed = 1.8f;
        public const float DefaultMaxLimbSpeed = 2.2f;
        // A swing foot peaks near 3.75x body speed, so this keeps up to about 1.45 m/s of walking.
        public const float DefaultWalkLimbSpeed = 5.5f;
        public const float DefaultMaxAngularDegPerSec = 240f;

        /// <summary>
        /// Frame-rate-independent exponential smoothing factor: 1 - exp(-rate * dt).
        /// </summary>
        public static float ExpAlpha(float rate, float dt)
        {
            return 1f - Mathf.Exp(-Mathf.Max(0.1f, rate) * Mathf.Max(0f, dt));
        }

        /// <summary>
        /// Advances a controller position using exponential smoothing, a smooth takeover ramp,
        /// and a hard linear velocity cap (core vs. limb).
        /// maxSpeedOverride can only lower the cap; pass 0 to use the default.
        /// </summary>
        public static Vector3 SmoothStepPosition(
            Vector3 currentPos,
            Vector3 targetPos,
            float rate,
            float takeoverBlend,
            bool isCoreController,
            bool isWalkingLimb,
            float maxSpeedOverride,
            float dt)
        {
            float safeDt = Mathf.Max(0f, dt);
            if (safeDt <= 1e-6f) return currentPos;

            float ramp = Mathf.Clamp01(takeoverBlend);
            float alpha = ExpAlpha(rate, safeDt) * Mathf.Lerp(0.15f, 1f, ramp);

            Vector3 nextPos = Vector3.Lerp(currentPos, targetPos, alpha);
            Vector3 delta = nextPos - currentPos;

            float limbCap = isWalkingLimb
                ? Mathf.Lerp(DefaultMaxLimbSpeed, DefaultWalkLimbSpeed, ramp)
                : DefaultMaxLimbSpeed;
            float baseCap = isCoreController ? DefaultMaxCoreSpeed : limbCap;
            float speedLimit = (maxSpeedOverride > 0f) ? Mathf.Min(maxSpeedOverride, baseCap) : baseCap;

            float maxStep = speedLimit * Mathf.Lerp(0.25f, 1f, ramp) * safeDt;
            float distSqr = delta.sqrMagnitude;
            if (distSqr > maxStep * maxStep && distSqr > 1e-12f)
            {
                nextPos = currentPos + delta * (maxStep / Mathf.Sqrt(distSqr));
            }
            return nextPos;
        }

        /// <summary>
        /// Advances a controller orientation via Slerp followed by an angular velocity clamp.
        /// </summary>
        public static Quaternion SmoothStepRotation(
            Quaternion currentRot,
            Quaternion targetRot,
            float rate,
            float takeoverBlend,
            float maxDegPerSec,
            float dt)
        {
            float safeDt = Mathf.Max(0f, dt);
            if (safeDt <= 1e-6f) return currentRot;

            float ramp = Mathf.Clamp01(takeoverBlend);
            float alpha = ExpAlpha(rate, safeDt) * Mathf.Lerp(0.15f, 1f, ramp);
            Quaternion slerped = Quaternion.Slerp(currentRot, targetRot, alpha);
            float degCap = (maxDegPerSec > 0f) ? maxDegPerSec : DefaultMaxAngularDegPerSec;
            return Quaternion.RotateTowards(currentRot, slerped, degCap * safeDt);
        }

        /// <summary>
        /// Critically damped second-order spring step (zeta = 1) for a 3D position.
        /// Review target: candidate replacement for raw exponential smoothing on posture transitions
        /// (e.g. stand-to-sit, walk-to-lean, idle settle) to add natural momentum without overshoot.
        /// </summary>
        public static Vector3 CriticallyDampedSpringPosition(
            Vector3 currentPos,
            Vector3 targetPos,
            ref Vector3 velocity,
            float smoothTime,
            float maxSpeed,
            float dt)
        {
            float safeDt = Mathf.Max(0f, dt);
            if (safeDt <= 1e-6f) return currentPos;

            float omega = 2f / Mathf.Max(0.0001f, smoothTime);
            float x = omega * safeDt;
            float expFactor = 1f / (1f + x + 0.48f * x * x + 0.235f * x * x * x);

            Vector3 change = currentPos - targetPos;
            float maxChange = maxSpeed * smoothTime;
            float maxChangeSqr = maxChange * maxChange;
            float changeSqr = change.sqrMagnitude;
            if (maxSpeed > 0f && changeSqr > maxChangeSqr && changeSqr > 1e-12f)
            {
                change = change * (maxChange / Mathf.Sqrt(changeSqr));
            }

            Vector3 clampedTarget = currentPos - change;
            Vector3 temp = (velocity + omega * change) * safeDt;
            velocity = (velocity - omega * temp) * expFactor;
            Vector3 output = clampedTarget + (change + temp) * expFactor;

            // Guard against numerical overshoot on large dt spikes.
            if (Vector3.Dot(targetPos - currentPos, output - targetPos) > 0f)
            {
                output = targetPos;
                velocity = Vector3.zero;
            }
            return output;
        }

        /// <summary>
        /// Zero-vector and collinearity guarded Quaternion.LookRotation.
        /// </summary>
        public static Quaternion SafeLookRotation(Vector3 fwd, Vector3 up, Quaternion fallback)
        {
            if (fwd.sqrMagnitude <= 1e-6f) return fallback;
            if (up.sqrMagnitude <= 1e-6f) up = Vector3.up;
            Vector3 fn = fwd.normalized;
            Vector3 un = up.normalized;
            if (Mathf.Abs(Vector3.Dot(fn, un)) > 0.9999f) return fallback;
            return Quaternion.LookRotation(fn, un);
        }

        /// <summary>
        /// Extracts the horizontal yaw-only rotation from an arbitrary quaternion.
        /// </summary>
        public static Quaternion ExtractYawRotation(Quaternion rot)
        {
            Vector3 fwd = rot * Vector3.forward;
            fwd.y = 0f;
            return SafeLookRotation(fwd, Vector3.up, Quaternion.identity);
        }

        /// <summary>
        /// Returns normalized horizontal forward direction from a rotation.
        /// </summary>
        public static Vector3 FlatForward(Quaternion rot)
        {
            Vector3 fwd = rot * Vector3.forward;
            fwd.y = 0f;
            if (fwd.sqrMagnitude < 0.0001f) return Vector3.forward;
            return fwd.normalized;
        }

        /// <summary>
        /// Clamps an angle in degrees (0..360 or -180..180) to [minDeg, maxDeg].
        /// </summary>
        public static float ClampSignedAngle(float angleDeg, float minDeg, float maxDeg)
        {
            while (angleDeg > 180f) angleDeg -= 360f;
            while (angleDeg < -180f) angleDeg += 360f;
            return Mathf.Clamp(angleDeg, minDeg, maxDeg);
        }
    }
}
