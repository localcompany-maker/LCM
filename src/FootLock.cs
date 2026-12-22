using UnityEngine;

namespace MotionMath
{
    /// <summary>
    /// Holds one planted foot still in the world while the body moves and turns over it.
    /// Use one instance per foot, between GaitMath.EvaluateFootTarget and MotionBlend smoothing.
    /// Walking: locks during stance and blends back to the gait target during swing.
    /// Standing or turning on the spot: takes small steps, one foot at a time, when the body has moved too far.
    /// Zero heap allocations per call; Unity 2018.1 / C# 4.0 compatible.
    /// </summary>
    public class FootLock
    {
        // Standing: step when the foot is this far from its neutral place.
        public float IdleStepDistance = 0.08f;
        public float IdleStepYawDeg = 25f;

        // Walking: hard limits. A foot past these takes an early step, or pivots if the other is in the air.
        public float MaxDistance = 0.22f;
        public float MaxYawDeg = 45f;

        public float StepDuration = 0.32f;
        public float StepHeight = 0.05f;

        private const float WalkSpeedOn = 0.10f;
        private const float WalkSpeedOff = 0.05f;
        private const float TeleportDistance = 1.0f;
        private const float LandBlendEnd = 0.86f; // share of a swing or step after which the foot only moves down
        private const float LateSwing = 0.25f;    // past this, joining the gait swing would drag the foot

        private const int ModePlanted = 0;
        private const int ModeSwing = 1; // follows the gait swing
        private const int ModeStep = 2;  // self-timed step

        private bool _hasState;
        private int _mode;
        private bool _walking;
        private Vector3 _pos;
        private float _yaw;
        private float _strain;

        private Vector3 _offset;
        private float _yawOffset;
        private float _blendStart;
        private Vector3 _stepFrom;
        private float _stepFromYaw;
        private float _stepTime;
        private float _stepLift;

        /// <summary>
        /// True while the foot is on the floor and held. Use it to switch joint strength.
        /// </summary>
        public bool IsPlanted
        {
            get { return _hasState && _mode == ModePlanted; }
        }

        /// <summary>
        /// How far the planted foot is from its limits. 1 = at the limit.
        /// </summary>
        public float Strain
        {
            get { return _strain; }
        }

        /// <summary>
        /// Call after a teleport, scene load, or when standing up from a seat.
        /// </summary>
        public void Reset()
        {
            _hasState = false;
            _mode = ModePlanted;
            _walking = false;
            _strain = 0f;
        }

        /// <summary>
        /// Call every frame for both feet, with the outputs of EvaluateFootTarget.
        /// plantedY is the foot height when standing (floorY + neutralFootLocal.y). groundSpeed is the same
        /// value passed to AdvancePhase. otherFoot is the FootLock of the other leg.
        /// </summary>
        public void Evaluate(
            Vector3 gaitPos,
            Quaternion gaitRot,
            Quaternion rootYaw,
            float legPhase,
            float groundSpeed,
            float plantedY,
            FootLock otherFoot,
            float dt,
            out Vector3 footPos,
            out Quaternion footRot)
        {
            float safeDt = Mathf.Max(0f, dt);
            float bodyYaw = YawOf(rootYaw);
            float speed = Mathf.Abs(groundSpeed);
            _walking = _walking ? speed > WalkSpeedOff : speed > WalkSpeedOn;

            float cycle = GaitMath.StanceCycle(legPhase);
            bool gaitSwing = _walking && cycle >= GaitMath.StanceDuty;
            float swingT = Mathf.Clamp01((cycle - GaitMath.StanceDuty) / (1f - GaitMath.StanceDuty));

            if (!_hasState || FlatDistance(_pos, gaitPos) > TeleportDistance)
            {
                _hasState = true;
                _mode = ModePlanted;
                _pos = new Vector3(gaitPos.x, plantedY, gaitPos.z);
                _yaw = bodyYaw;
            }

            if (_mode == ModeSwing && !gaitSwing)
            {
                if (_walking) Plant(plantedY);
                else StartStep(plantedY, gaitPos); // stopped mid-swing: finish the step
            }

            if (_mode == ModePlanted)
            {
                _strain = ComputeStrain(gaitPos, bodyYaw);
                if (gaitSwing && swingT < LateSwing)
                {
                    StartSwing(gaitPos, bodyYaw, swingT);
                }
                else if (gaitSwing && _strain > 0.3f)
                {
                    StartStep(plantedY, gaitPos); // walking began mid-swing: take a proper first step
                }
                else if (_strain > 1f && !IsAirborne(otherFoot) && (otherFoot == null || _strain >= otherFoot._strain))
                {
                    StartStep(plantedY, gaitPos);
                }
                else
                {
                    HoldWithinLimits(gaitPos, bodyYaw);
                }
            }

            if (_mode == ModeSwing)
            {
                // Release offset fades out before touchdown, so the foot lands on the gait target.
                float w = 1f - Smooth01((swingT - _blendStart) / Mathf.Max(0.05f, LandBlendEnd - _blendStart));
                _pos = gaitPos + _offset * w;
                _pos.y = Mathf.Max(plantedY, _pos.y);
                _yaw = bodyYaw + _yawOffset * w;
            }
            else if (_mode == ModeStep)
            {
                _stepTime += safeDt;
                float t = Mathf.Clamp01(_stepTime / Mathf.Max(0.1f, StepDuration));
                float w = Smooth01(t / LandBlendEnd);
                float bump = 4f * t * (1f - t);
                _pos.x = Mathf.Lerp(_stepFrom.x, gaitPos.x, w);
                _pos.z = Mathf.Lerp(_stepFrom.z, gaitPos.z, w);
                _pos.y = plantedY + (_stepFrom.y - plantedY) * (1f - w) + _stepLift * bump * bump;
                _yaw = _stepFromYaw + DeltaDeg(_stepFromYaw, bodyYaw) * w;
                if (t >= 1f) Plant(plantedY);
            }

            footPos = _pos;
            if (_mode != ModePlanted) _strain = 0f;
            // Keep heel/toe pitch from the gait; replace only the heading.
            footRot = Quaternion.Euler(0f, DeltaDeg(bodyYaw, _yaw), 0f) * gaitRot;
        }

        private static bool IsAirborne(FootLock foot)
        {
            return foot != null && foot._hasState && foot._mode != ModePlanted;
        }

        private void Plant(float plantedY)
        {
            _mode = ModePlanted;
            _pos.y = plantedY;
        }

        private void StartSwing(Vector3 gaitPos, float bodyYaw, float swingT)
        {
            _mode = ModeSwing;
            _offset = _pos - gaitPos;
            _yawOffset = DeltaDeg(bodyYaw, _yaw);
            _blendStart = swingT;
        }

        private void StartStep(float plantedY, Vector3 gaitPos)
        {
            _stepLift = (_pos.y > plantedY + 0.03f)
                ? 0f
                : StepHeight + 0.15f * Mathf.Min(0.3f, FlatDistance(_pos, gaitPos));
            _mode = ModeStep;
            _stepFrom = _pos;
            _stepFromYaw = _yaw;
            _stepTime = 0f;
        }

        private float ComputeStrain(Vector3 gaitPos, float bodyYaw)
        {
            float maxDist = _walking ? MaxDistance : IdleStepDistance;
            float maxYaw = _walking ? MaxYawDeg : IdleStepYawDeg;
            float dist = FlatDistance(_pos, gaitPos) / Mathf.Max(0.01f, maxDist);
            float yaw = Mathf.Abs(DeltaDeg(bodyYaw, _yaw)) / Mathf.Max(1f, maxYaw);
            return Mathf.Max(dist, yaw);
        }

        // Last resort while the other foot is in the air: drag or pivot rather than overstretch the leg.
        private void HoldWithinLimits(Vector3 gaitPos, float bodyYaw)
        {
            float dist = FlatDistance(_pos, gaitPos);
            if (dist > MaxDistance)
            {
                float k = MaxDistance / dist;
                _pos.x = gaitPos.x + (_pos.x - gaitPos.x) * k;
                _pos.z = gaitPos.z + (_pos.z - gaitPos.z) * k;
            }
            float yaw = DeltaDeg(bodyYaw, _yaw);
            _yaw = bodyYaw + Mathf.Clamp(yaw, -MaxYawDeg, MaxYawDeg);
        }

        private static float FlatDistance(Vector3 a, Vector3 b)
        {
            float dx = a.x - b.x;
            float dz = a.z - b.z;
            return Mathf.Sqrt(dx * dx + dz * dz);
        }

        private static float YawOf(Quaternion rot)
        {
            Vector3 fwd = rot * Vector3.forward;
            return Mathf.Atan2(fwd.x, fwd.z) * Mathf.Rad2Deg;
        }

        // Shortest signed turn from a to b, in degrees.
        private static float DeltaDeg(float a, float b)
        {
            return Mathf.Repeat(b - a + 180f, 360f) - 180f;
        }

        private static float Smooth01(float t)
        {
            t = Mathf.Clamp01(t);
            return t * t * (3f - 2f * t);
        }
    }
}
