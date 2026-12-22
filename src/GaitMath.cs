using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Pure bipedal gait kinematics extracted for external mathematical review.
    /// Zero heap allocations per call; Unity 2018.1 / C# 4.0 compatible.
    /// </summary>
    public class GaitMath
    {
        public const float NaturalFullStrideLength = 0.90f;
        public const float StylizedFullStrideLength = 1.12f;
        public const float MinStrideFrequencyHz = 0.35f;

        private float _gaitPhase;

        public float GaitPhase
        {
            get { return _gaitPhase; }
            set { _gaitPhase = value; }
        }

        public void ResetPhase()
        {
            _gaitPhase = 0f;
        }

        /// <summary>
        /// Advances the gait cycle matched to forward ground speed and full 2-step stride length.
        /// Phase convention: sin(phase) = +1 at left heel-strike, cos(phase) = +1 at left mid-swing.
        /// </summary>
        public float AdvancePhase(float forwardSpeed, bool stylizedWalk, float dt)
        {
            float fullStride = stylizedWalk ? StylizedFullStrideLength : NaturalFullStrideLength;
            float strideFreq = Mathf.Max(MinStrideFrequencyHz, Mathf.Abs(forwardSpeed) / fullStride);
            _gaitPhase += strideFreq * Mathf.PI * 2f * dt;
            if (_gaitPhase > Mathf.PI * 200f)
            {
                _gaitPhase -= Mathf.PI * 200f;
            }
            return _gaitPhase;
        }

        /// <summary>
        /// Computes pelvis and upper-torso gait targets (lateral sway, inverted-pendulum bob,
        /// hip/pelvis roll and yaw, and contrapposto chest counter-rotation).
        /// </summary>
        public void EvaluateCorePose(
            Vector3 rootPos,
            Quaternion rootYaw,
            Vector3 neutralPelvisLocal,
            Quaternion neutralPelvisRot,
            Vector3 neutralAbdomenLocal,
            Quaternion neutralAbdomenRot,
            Vector3 neutralChestLocal,
            Quaternion neutralChestRot,
            float intensity,
            bool stylizedWalk,
            out Vector3 pelvisPos,
            out Quaternion pelvisRot,
            out Vector3 abdomenPos,
            out Quaternion abdomenRot,
            out Vector3 chestPos,
            out Quaternion chestRot)
        {
            float inten = Mathf.Clamp01(intensity);
            float s = Mathf.Sin(_gaitPhase);
            float c = Mathf.Cos(_gaitPhase);

            float hipSwayAmp = (stylizedWalk ? 0.080f : 0.035f) * inten;
            float hipBobAmp = (stylizedWalk ? 0.017f : 0.013f) * inten;
            float hipRollDeg = (stylizedWalk ? 9.5f : 4.0f) * inten;
            float pelvisRollDeg = (stylizedWalk ? 11.5f : 4.0f) * inten;
            float hipYawDeg = (stylizedWalk ? 13.0f : 5.0f) * inten;
            float chestCounterYawDeg = (stylizedWalk ? 10.0f : 4.0f) * inten;
            float chestCounterRollDeg = (stylizedWalk ? 6.5f : 2.0f) * inten;
            float chestPosturePitch = (stylizedWalk ? -1.5f : 2.5f) * inten;

            // Inverted-pendulum vertical bob: 0 at mid-stance (|c|=1), -hipBobAmp at double-support (|s|=1).
            float bob = -Mathf.Abs(s) * hipBobAmp;
            // Lateral weight shift toward stance leg.
            float sway = c * hipSwayAmp;

            Vector3 pLocal = neutralPelvisLocal + new Vector3(sway * 0.92f, bob, 0f);
            pelvisPos = rootPos + rootYaw * pLocal;
            pelvisRot = rootYaw * Quaternion.Euler(0f, s * hipYawDeg, c * pelvisRollDeg) * neutralPelvisRot;

            Vector3 aLocal = neutralAbdomenLocal + new Vector3(sway * 0.68f, bob * 0.90f, 0f);
            abdomenPos = rootPos + rootYaw * aLocal;
            abdomenRot = rootYaw * Quaternion.Euler(0f, s * (hipYawDeg * 0.25f), c * (hipRollDeg * 0.20f)) * neutralAbdomenRot;

            Vector3 cLocal = neutralChestLocal + new Vector3(sway * 0.42f, bob * 0.80f, (stylizedWalk ? 0.005f : 0.020f) * inten);
            chestPos = rootPos + rootYaw * cLocal;
            chestRot = rootYaw * Quaternion.Euler(chestPosturePitch, -s * chestCounterYawDeg, -c * chestCounterRollDeg) * neutralChestRot;
        }

        /// <summary>
        /// Computes a single foot target position and ankle pitch along the gait cycle.
        /// Pass sideSign = -1 for left foot (phase) and +1 for right foot (phase + PI).
        /// </summary>
        public void EvaluateFootTarget(
            Vector3 rootPos,
            Quaternion rootYaw,
            Vector3 neutralFootLocal,
            Quaternion neutralFootRot,
            float floorY,
            float legPhase,
            float sideSign,
            float baseStepHeight,
            float intensity,
            bool stylizedWalk,
            out Vector3 footPos,
            out Quaternion footRot)
        {
            float inten = Mathf.Clamp01(intensity);
            float s = Mathf.Sin(legPhase);
            float c = Mathf.Cos(legPhase);

            float strideHalf = (stylizedWalk ? 0.38f : 0.26f) * inten;
            float stepLift = Mathf.Max(baseStepHeight, stylizedWalk ? 0.135f : 0.095f) * inten;

            float zOffset = strideHalf * s;
            float liftNorm = Mathf.Max(0f, c);
            float liftY = Mathf.Pow(liftNorm, 0.85f) * stepLift;

            Vector3 local = neutralFootLocal;
            local.z += zOffset;

            if (stylizedWalk)
            {
                // Narrow centerline track with mid-swing lateral clearance so ankles do not clip.
                float targetX = -sideSign * 0.025f;
                float swingClearance = sideSign * 0.045f * liftNorm;
                local.x = Mathf.Lerp(local.x, targetX + swingClearance, inten);
            }
            else
            {
                float targetX = sideSign * 0.095f;
                local.x = Mathf.Lerp(local.x, targetX, inten * 0.6f);
            }

            footPos = rootPos + rootYaw * local;
            footPos.y = floorY + neutralFootLocal.y + liftY;

            // Ankle pitch: toes up (-pitch) into heel-strike, flat in mid-stance, heel up (+pitch) on toe-off.
            float strikeWindow = Mathf.Clamp01(s) * Mathf.Clamp01((c + 0.35f) / 1.35f);
            float pushWindow = Mathf.Clamp01(-s) * Mathf.Clamp01((0.45f - c) / 1.45f);
            float heelStrikeDeg = stylizedWalk ? -18f : -11f;
            float toeOffDeg = stylizedWalk ? 26f : 15f;
            float anklePitch = (heelStrikeDeg * strikeWindow + toeOffDeg * pushWindow) * inten;

            footRot = rootYaw * Quaternion.Euler(anklePitch, 0f, 0f) * neutralFootRot;
        }

        /// <summary>
        /// Computes forward-biased knee pole hint to prevent knee inversion during swing.
        /// </summary>
        public Vector3 EvaluateKneeHint(
            Vector3 rootPos,
            Quaternion rootYaw,
            Vector3 neutralKneeLocal,
            Vector3 neutralFootLocal,
            Vector3 currentFootPos)
        {
            Vector3 fwd = rootYaw * Vector3.forward;
            fwd.y = 0f;
            if (fwd.sqrMagnitude > 0.0001f) fwd.Normalize();
            else fwd = Vector3.forward;

            Vector3 neutralKnee = rootPos + rootYaw * neutralKneeLocal;
            Vector3 neutralFoot = rootPos + rootYaw * neutralFootLocal;
            Vector3 swing = currentFootPos - neutralFoot;
            float lift = Mathf.Max(0f, swing.y);

            return neutralKnee
                + new Vector3(swing.x, 0f, swing.z) * 0.55f
                + fwd * (0.035f + lift * 1.25f)
                + Vector3.up * (lift * 0.45f);
        }

        /// <summary>
        /// Computes opposing-phase pendulum arm swing target.
        /// Pass sideSign = -1 for left hand, +1 for right hand.
        /// </summary>
        public Vector3 EvaluateHandSwing(
            Vector3 rootPos,
            Quaternion rootYaw,
            Vector3 neutralHandLocal,
            float sideSign,
            float intensity,
            bool stylizedWalk)
        {
            float inten = Mathf.Clamp01(intensity);
            float s = Mathf.Sin(_gaitPhase);
            float armSwingAmp = (stylizedWalk ? 0.34f : 0.23f) * inten;
            float swingZ = sideSign * s * armSwingAmp;

            Vector3 local = neutralHandLocal;
            local.z += swingZ;
            float swingNorm = Mathf.Abs(swingZ) / Mathf.Max(0.01f, stylizedWalk ? 0.34f : 0.23f);
            local.y += swingNorm * swingNorm * (stylizedWalk ? 0.06f : 0.04f) * inten;
            return rootPos + rootYaw * local;
        }

        /// <summary>
        /// Smoothly rotates root yaw toward a desired horizontal facing direction during pivot turns.
        /// </summary>
        public Quaternion EvaluatePivotYaw(Quaternion currentYaw, Vector3 desiredHorizontalDir, float maxTurnDegPerSec, float dt)
        {
            Vector3 flat = new Vector3(desiredHorizontalDir.x, 0f, desiredHorizontalDir.z);
            if (flat.sqrMagnitude <= 1e-6f) return currentYaw;
            Quaternion targetYaw = Quaternion.LookRotation(flat.normalized, Vector3.up);
            return Quaternion.RotateTowards(currentYaw, targetYaw, Mathf.Max(1f, maxTurnDegPerSec) * dt);
        }
    }
}
