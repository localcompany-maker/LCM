using System;
using UnityEngine;
using MotionMath;
public static class Tests
{
    static int fails;
    static void Check(string name, bool ok, string detail) { Console.WriteLine((ok ? "PASS " : "FAIL ") + name + "  [" + detail + "]"); if (!ok) fails++; }
    static readonly Quaternion I = Quaternion.identity;

    // Worst world-space speed of a grounded foot while the body moves at speed v.
    static void Slide(float v, bool style)
    {
        GaitMath g = new GaitMath(); float dt = 1f / 90, z = 0, worst = 0, peak = 0; Vector3 last = Vector3.zero; bool had = false;
        for (int i = 0; i < 900; i++)
        {
            z += v * dt; g.AdvancePhase(v, style, dt); Vector3 f; Quaternion q;
            g.EvaluateFootTarget(new Vector3(0, 0, z), I, new Vector3(-.1f, .08f, 0), I, 0, g.GaitPhase, -1, .1f, 1, style, out f, out q);
            if (i > 200 && had) { float s = Mathf.Abs(f.z - last.z) / dt; if (f.y < .0801f && last.y < .0801f) worst = Mathf.Max(worst, s); peak = Mathf.Max(peak, s); }
            last = f; had = true;
        }
        Check("planted foot does not slide, v=" + v + (style ? " stylized" : ""), worst < 0.03f, "slide " + worst.ToString("F3") + " m/s, swing peak " + peak.ToString("F2"));
    }

    // Speed ramps 0 to 0.85 m/s over 0.3 s, as the real controller does.
    static void StartUp(int sign)
    {
        GaitMath g = new GaitMath(); float dt = 1f / 90, z = 0, worst = 0; Vector3[] last = new Vector3[2];
        for (int i = 0; i < 90; i++)
        {
            float v = sign * .85f * Mathf.Clamp01(i * dt / .3f); z += v * dt; g.AdvancePhase(v, false, dt);
            for (int k = 0; k < 2; k++)
            {
                Vector3 f; Quaternion q; g.EvaluateFootTarget(new Vector3(0, 0, z), I, new Vector3(0, .08f, 0), I, 0, g.GaitPhase + k * Mathf.PI, 1, .1f, 1, false, out f, out q);
                if (i > 0 && f.y < .0801f && last[k].y < .0801f) worst = Mathf.Max(worst, Mathf.Abs(f.z - last[k].z) / dt); last[k] = f;
            }
        }
        Check("starting to walk" + (sign < 0 ? " backward" : "") + ": little foot slide", worst < .35f, "worst " + worst.ToString("F2") + " m/s");
    }

    static void Ankles(int sign)
    {
        GaitMath g = new GaitMath(); g.AdvancePhase(sign * .85f, false, 1); g.GaitPhase = 0; float flat = 0, jump = 0, prev = 0, land = 0;
        for (int i = 0; i <= 2000; i++)
        {
            float c = i / 2000f; Vector3 f; Quaternion q; g.EvaluateFootTarget(Vector3.zero, I, Vector3.zero, I, 0, (c + .2f) * 2 * Mathf.PI, 1, .1f, 1, false, out f, out q);
            float deg = 2 * (float)Math.Asin(q.x) * 57.3f; if (c > .11f && c < .49f) flat = Mathf.Max(flat, Mathf.Abs(deg));
            if (i > 0) jump = Mathf.Max(jump, Mathf.Abs(deg - prev)); prev = deg; if (i == 1999) land = deg;
        }
        Check("ankle flat in mid-stance" + (sign < 0 ? ", backward" : ""), flat < .05f && jump < .3f && land * sign < 0, "mid-stance " + flat.ToString("F1") + " deg, landing " + land.ToString("F0") + " deg, largest step " + jump.ToString("F2"));
    }

    // Speed and heading over time -> planted feet must not move, turn little, and never both leave the floor.
    static void Lock(string name, float speed, float stopAt, float turnDeg, float turnRate, float seconds, float maxPivot)
    {
        GaitMath g = new GaitMath(); FootLock[] lk = new FootLock[] { new FootLock(), new FootLock() }; Vector3[] last = new Vector3[2]; float[] lastYaw = new float[2], pivot = new float[2]; bool[] was = new bool[2];
        float dt = 1f / 90, slip = 0, worstPivot = 0, jump = 0, twist = 0, air = 0, off = 0; int landings = 0, lateSteps = 0; Vector3 pos = Vector3.zero;
        for (int i = 0; i < seconds * 90; i++)
        {
            float t = i * dt, v = speed * Mathf.Clamp01(t / .3f) * Mathf.Clamp01((stopAt - t) / .3f), y = turnDeg < 0 ? t * turnRate : Mathf.Clamp((t - 1) * turnRate, 0, turnDeg); Quaternion yaw = Quaternion.Euler(0, y, 0);
            pos = pos + yaw * Vector3.forward * (v * dt); g.AdvancePhase(v, false, dt); int up = 0; off = 0;
            for (int k = 0; k < 2; k++)
            {
                float side = k == 0 ? -1 : 1, ph = g.GaitPhase + k * Mathf.PI; Vector3 raw, f; Quaternion q;
                g.EvaluateFootTarget(pos, yaw, new Vector3(side * .1f, .08f, 0), I, 0, ph, side, .1f, Mathf.Clamp01(Mathf.Abs(v) / .4f), false, out raw, out q);
                lk[k].Evaluate(raw, q, yaw, ph, v, .08f, lk[1 - k], dt, out f, out q);
                Vector3 fw = q * Vector3.forward; float fy = Mathf.Atan2(fw.x, fw.z) * Mathf.Rad2Deg; bool pl = lk[k].IsPlanted;
                if (pl && was[k]) { slip = Mathf.Max(slip, (f - last[k]).magnitude); pivot[k] += Mathf.Abs(Mathf.Repeat(fy - lastYaw[k] + 180, 360) - 180); worstPivot = Mathf.Max(worstPivot, pivot[k]); } else pivot[k] = 0;
                if (pl && !was[k] && i > 0) { landings++; if (t > seconds - 1) lateSteps++; }
                if (i > 0) jump = Mathf.Max(jump, (f - last[k]).magnitude); if (!pl) up++;
                twist = Mathf.Max(twist, Mathf.Abs(Mathf.Repeat(fy - y + 180, 360) - 180)); off = Mathf.Max(off, new Vector3(f.x - raw.x, 0, f.z - raw.z).magnitude); last[k] = f; lastYaw[k] = fy; was[k] = pl;
            }
            if (up == 2) air += dt;
        }
        bool settles = speed == 0 || stopAt < 90;
        Check("foot lock: " + name, slip < .0005f && worstPivot <= maxPivot && jump < .06f && air < .05f && landings > 1 && (!settles || (lateSteps == 0 && off < .081f)), "slip " + (slip * 100).ToString("F2") + " cm, pivot " + worstPivot.ToString("F0") + " deg, twist " + twist.ToString("F0") + " deg, both up " + air.ToString("F2") + " s, largest step " + (jump * 100).ToString("F1") + " cm, landings " + landings);
    }

    static void LockReset()
    {
        FootLock l = new FootLock(); Vector3 f; Quaternion q; l.Evaluate(new Vector3(0, .08f, 0), I, I, Mathf.PI, 0, .08f, null, .011f, out f, out q);
        l.Evaluate(new Vector3(5, .08f, 0), I, I, Mathf.PI, 0, .08f, null, .011f, out f, out q); bool jumped = Mathf.Abs(f.x - 5) < .001f;
        l.Reset(); l.Evaluate(new Vector3(5.5f, .08f, 0), I, I, Mathf.PI, 0, .08f, null, .011f, out f, out q);
        Check("foot lock: teleport and Reset", jumped && Mathf.Abs(f.x - 5.5f) < .001f && l.IsPlanted, "foot follows the body");
    }

    static System.Random rnd = new System.Random(5);
    static float U(float a, float b) { return a + (b - a) * (float)rnd.NextDouble(); }
    static Vector3 V(float s) { return new Vector3(U(-s, s), U(-s, s), U(-s, s)); }
    static Quaternion Q() { return Quaternion.Euler(U(-180, 180), U(-180, 180), U(-180, 180)); }

    // Same walk for short, normal and long legs: no slide, and the hip height rule never overstretches a leg.
    static void Legs(float leg)
    {
        GaitMath g = new GaitMath(); g.LegScale = leg / GaitMath.DefaultLegLength; float v = .85f * Mathf.Sqrt(g.LegScale), dt = 1f / 90, z = 0, slide = 0, stretch = 0, low = 9, high = 0, hipJump = 0, lastHip = -1, maxLeg = .996f * leg; Vector3[] last = new Vector3[2];
        for (int i = 0; i < 900; i++)
        {
            z += v * dt; g.AdvancePhase(v, false, dt); float hip = 9; Vector3[] f = new Vector3[2]; Vector3[] h = new Vector3[2]; bool[] down = new bool[2];
            for (int k = 0; k < 2; k++)
            {
                float s = k == 0 ? -1 : 1; Quaternion q; g.EvaluateFootTarget(new Vector3(0, 0, z), I, new Vector3(s * .1f, .08f, 0), I, 0, g.GaitPhase + k * Mathf.PI, s, 0, 1, false, out f[k], out q);
                h[k] = new Vector3(s * .09f, 0, z); down[k] = f[k].y < .0801f; if (down[k]) hip = Mathf.Min(hip, ReachMath.MaxHipHeight(h[k], f[k], maxLeg));
                if (i > 200 && down[k] && last[k].y < .0801f) slide = Mathf.Max(slide, Mathf.Abs(f[k].z - last[k].z) / dt); last[k] = f[k];
            }
            if (i > 200)
            {
                for (int k = 0; k < 2; k++) if (down[k]) { h[k].y = hip; stretch = Mathf.Max(stretch, (h[k] - f[k]).magnitude - maxLeg); }
                low = Mathf.Min(low, hip); high = Mathf.Max(high, hip); hipJump = Mathf.Max(hipJump, Mathf.Abs(hip - lastHip));
            }
            lastHip = hip;
        }
        Check("legs of " + leg.ToString("F2") + " m", slide < .03f && stretch < 1e-4f && Mathf.Abs(g.StrideLength - .9f * g.LegScale) < .001f, "stride " + g.StrideLength.ToString("F2") + " m, slide " + slide.ToString("F3") + " m/s, hip limit " + low.ToString("F2") + "-" + high.ToString("F2") + " m, largest hip step " + (hipJump * 100).ToString("F1") + " cm");
    }

    static void Reach()
    {
        float contact = 0, surface = 0, bones = 0, swing = 0;
        for (int i = 0; i < 20000; i++)
        {
            Vector3 a = V(1), b = a + V(.2f), p, n, ab = b - a; float rad = U(.01f, .05f); ReachMath.CapsuleSurfacePoint(a, b, rad, a + V(.5f), out p, out n);
            float t = Mathf.Clamp01(Vector3.Dot(p - a, ab) / ab.sqrMagnitude); surface = Mathf.Max(surface, Mathf.Abs((p - a - ab * t).magnitude - rad));
            Quaternion par = Q(), rest = Q(), c = ReachMath.ClampRelative(Q(), par, rest, Vector3.forward, 50, 70); Vector3 off = V(.1f);
            contact = Mathf.Max(contact, (ReachMath.PositionForContact(p, c, off) + c * off - p).magnitude);
            swing = Mathf.Max(swing, Mathf.Acos(Mathf.Clamp((Quaternion.Inverse(par * rest) * c * Vector3.forward).z, -1, 1)) * Mathf.Rad2Deg);
            Vector3 s = V(.3f), w = s + V(.5f), e; ReachMath.SolveElbow(s, ref w, s + V(1), .28f, .25f, .5f, out e);
            bones = Mathf.Max(bones, Mathf.Max(Mathf.Abs((e - s).magnitude - .28f), Mathf.Abs((e - w).magnitude - .25f)));
        }
        Check("reach: contact point lands on the capsule", contact < 1e-5f && surface < 1e-5f, "error " + (contact * 1000).ToString("F4") + " mm");
        Check("reach: bone lengths and joint limits hold", bones < 2e-4f && swing < 50.1f, "bone error " + (bones * 1000).ToString("F2") + " mm, swing " + swing.ToString("F1") + " of 50 deg");
        Vector3 hip = new Vector3(0, .93f, 0), ch = new Vector3(0, 1.2f, 0), sh = new Vector3(.17f, 1.36f, 0), goal = new Vector3(.17f, .9f, .45f);
        Quaternion q1 = ReachMath.LeanToReach(hip, sh, goal, .47f, .65f, 35); ch = hip + q1 * (ch - hip); sh = hip + q1 * (sh - hip); Quaternion q2 = ReachMath.LeanToReach(ch, sh, goal, .47f, 1, 20); sh = ch + q2 * (sh - ch);
        Check("reach: hips then chest lean is exact", Mathf.Abs((goal - sh).magnitude - .47f) < 1e-3f, "shoulder to wrist " + (goal - sh).magnitude.ToString("F3") + " m, wanted 0.470");
        float d1 = ReachMath.StandDistance(.47f, 0), d2 = ReachMath.StandDistance(.47f, .46f), d3 = ReachMath.StandDistance(.47f, .6f); Check("reach: standing distance", Mathf.Abs(d1 - .47f) < 1e-4f && Mathf.Abs(d2 - .0964f) < 1e-3f && d3 == 0, d1.ToString("F2") + ", " + d2.ToString("F2") + ", " + d3.ToString("F2") + " m");
        Vector3 hj = new Vector3(0, 0, 0); float rock = Mathf.Min(ReachMath.MaxHipHeight(hj, new Vector3(-.1f, .08f, 0), .817f), ReachMath.MaxHipHeight(hj, new Vector3(.1f, .23f, 0), .817f)); Check("one foot on a 15 cm box: hips follow the lower foot", Mathf.Abs(rock - .8909f) < 1e-3f, "hip limit " + rock.ToString("F3") + " m");
    }

    static void SideMesh()
    {
        MeshCollider m = new MeshCollider(); m.min = new Vector3(.1f, 0, .1f); m.max = new Vector3(1, 2, 1); Physics.World.Add(m); Vector3 p, n; float d; Collider c;
        bool side = new ObstacleSteer().ProbeForward3Height(Vector3.zero, 0, Vector3.forward, 1.15f, null, null, out p, out n, out d, out c); Physics.World.Clear();
        Check("non-convex corner off to the side is seen", side, "hit " + side);
    }

    // Old seat and target chair are both ignored; a wall behind them is not.
    static void SecondIgnore()
    {
        BoxCollider seat = new BoxCollider(), chair = new BoxCollider(); Box(-3, 3, .3f, .6f, 2, seat); Box(-3, 3, .8f, 1, 2, chair);
        Vector3 d; float b, h; bool with, without, wall, after; ObstacleSteer s = new ObstacleSteer();
        s.EvaluateSteering(1, Vector3.zero, 0, Vector3.forward, .05f, false, null, chair.transform, out d, out b, out without, out h);
        s.EvaluateSteering(2, Vector3.zero, 0, Vector3.forward, .05f, false, null, chair.transform, seat.transform, out d, out b, out with, out h);
        s.EvaluateSteering(3, Vector3.zero, 0, Vector3.forward, .05f, false, null, chair.transform, out d, out b, out after, out h);
        Box(-3, 3, .5f, .7f, 2, new BoxCollider());
        s.EvaluateSteering(4, Vector3.zero, 0, Vector3.forward, .05f, false, null, chair.transform, seat.transform, out d, out b, out wall, out h);
        Physics.World.Clear(); Check("second ignored object", without && !with && after && wall, "seat blocks without it, not with it; wall still blocks");
    }

    // Live test 2b: a 10 m wall straight ahead must end in blocked, and a new goal must release it.
    static void WideWall()
    {
        Box(-5, 5, 2.05f, 2.35f, 2.4f, new BoxCollider()); ObstacleSteer s = new ObstacleSteer(); GaitMath g = new GaitMath(); float dt = 1f / 90, t = 0, ang = 0, sp = 0, at = -1, jump = 0; Vector3 pos = Vector3.zero, goal = new Vector3(0, 0, 3.5f); int casts = 0; Vector3[] last = new Vector3[2]; bool held = true;
        for (int i = 0; i < 90 * 20; i++)
        {
            t += dt; Vector3 d; float b, h; bool bl; s.EvaluateSteering(t, pos, 0, goal - pos, sp, true, null, null, out d, out b, out bl, out h); casts = Math.Max(casts, s.LastCastCount);
            if (bl && at < 0) at = t; if (at > 0 && !bl) held = false;
            float da = (float)Math.Atan2(d.x, d.z) - ang; while (da > Mathf.PI) da -= 2 * Mathf.PI; while (da < -Mathf.PI) da += 2 * Mathf.PI; ang += Mathf.Clamp(da, -3.67f * dt, 3.67f * dt);
            sp = bl ? 0 : Mathf.MoveTowards(sp, .85f * b, 2.8f * dt); pos = pos + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * (sp * dt); g.AdvancePhase(sp, false, dt);
            for (int k = 0; k < 2; k++) { Vector3 f; Quaternion q; g.EvaluateFootTarget(pos, Quaternion.Euler(0, ang * 57.29578f, 0), new Vector3(k == 0 ? -.1f : .1f, .08f, 0), I, 0, g.GaitPhase + k * Mathf.PI, k == 0 ? -1 : 1, .1f, 1, false, out f, out q); if (i > 0) jump = Mathf.Max(jump, (f - last[k]).magnitude); last[k] = f; }
        }
        bool stuck = true; Vector3 d2; float b2, h2; for (int i = 0; i < 20; i++) { t += dt; s.EvaluateSteering(t, pos, 0, -Vector3.forward, 0, true, null, null, out d2, out b2, out stuck, out h2); }
        Physics.World.Clear(); Check("wide wall ends in blocked", at > 0 && at < 10 && held && !stuck, "blocked at " + at.ToString("F1") + " s and stays blocked, new goal releases it: " + !stuck);
        Check("scan is spread over frames", casts <= 4, "at most " + casts + " casts per frame"); Check("no foot jump at the wall, even with an instant stop", jump < .06f, "largest step " + (jump * 100).ToString("F1") + " cm");
    }

    static void CrowdedBuffer()
    {
        Transform self = new Transform(); for (int i = 0; i < 60; i++) { BoxCollider b = new BoxCollider(); b.transform = self; Box(-.1f, .1f, -.1f, .1f, 2, b); }
        Box(-1, 1, .9f, 1.1f, 2, new BoxCollider()); Vector3 p, n; float d; Collider c;
        bool hit = new ObstacleSteer().ProbeForward3Height(Vector3.zero, 0, Vector3.forward, 1.15f, self, null, out p, out n, out d, out c); Physics.World.Clear();
        Check("wall is seen behind 60 own colliders", hit, "hit " + hit);
    }

    static void Box(float x0, float x1, float z0, float z1, float h, Collider c)
    { c.min = new Vector3(x0, 0, z0); c.max = new Vector3(x1, h, z1); Physics.World.Add(c); }

    // Walk to a goal; the heading turns at 210 deg/s, movement follows the heading.
    static void Walk(string name, Vector3 pos, Vector3 goal, bool expectArrive, int maxReversals = 4)
    {
        ObstacleSteer s = new ObstacleSteer(); float dt = 1f / 90, t = 0, min = 9, ang = (float)Math.Atan2(goal.x - pos.x, goal.z - pos.z), turn = 0; int flips = 0, lastSign = 0;
        Physics.Casts = 0; bool arrived = false; float speed = 1.2f;
        for (int i = 0; i < 90 * 30 && !arrived; i++)
        {
            t += dt; Vector3 d, to = goal - pos; float b, hd; bool bl;
            s.EvaluateSteering(t, pos, 0, to, speed, true, null, null, out d, out b, out bl, out hd);
            float da = (float)Math.Atan2(d.x, d.z) - ang; while (da > Mathf.PI) da -= 2 * Mathf.PI; while (da < -Mathf.PI) da += 2 * Mathf.PI;
            float step = Mathf.Clamp(da, -3.67f * dt, 3.67f * dt); ang += step; turn += Mathf.Abs(step);
            int sg = Mathf.Abs(da) > .2f ? Math.Sign(da) : 0; if (sg != 0) { if (lastSign != 0 && sg != lastSign) flips++; lastSign = sg; }
            speed = 1.2f * b; pos = pos + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * (speed * dt);
            foreach (Collider c in Physics.World) { Vector3 p = new Vector3(pos.x, .3f, pos.z); min = Mathf.Min(min, (p - c.Nearest(p)).magnitude); }
            arrived = to.magnitude < .3f;
        }
        Check(name, arrived == expectArrive && min > .2f && flips <= maxReversals, (arrived ? "arrived" : "stopped") + " t=" + t.ToString("F1") + "s, closest " + min.ToString("F2") + " m, turned " + (turn * 57.3f).ToString("F0") + " deg, reversals " + flips + ", casts/s " + (Physics.Casts / t).ToString("F0"));
        Physics.World.Clear();
    }

    static void Overlap(string name, Collider c, Vector3 dir, bool expectHit)
    {
        Box(-1, 1, .1f, .5f, 2, c); MeshCollider.BadCalls = 0; Vector3 p, n; float d; Collider hc;
        bool hit = new ObstacleSteer().ProbeForward3Height(Vector3.zero, 0, dir, 1.15f, null, null, out p, out n, out d, out hc);
        Check(name, hit == expectHit && MeshCollider.BadCalls == 0, "hit " + hit + ", unsupported calls " + MeshCollider.BadCalls); Physics.World.Clear();
    }

    // Random furniture layouts. Some rooms have no way through, so 100% is not expected.
    static void Rooms(int seed)
    {
        System.Random r = new System.Random(seed); int n = 200, ok = 0, close = 0; float dt = 1f / 90;
        for (int i = 0; i < n; i++)
        {
            Physics.World.Clear(); int k = 2 + r.Next(5);
            for (int j = 0; j < k; j++)
            {
                float w = .3f + (float)r.NextDouble(), l = .3f + (float)r.NextDouble(), x = -1.8f + (float)r.NextDouble() * 3.6f, z = 1.3f + l / 2 + (float)r.NextDouble() * 3.5f;
                Box(x - w / 2, x + w / 2, z - l / 2, z + l / 2, r.Next(3) == 0 ? .5f : 1.6f, new BoxCollider());
            }
            ObstacleSteer s = new ObstacleSteer(); Vector3 pos = Vector3.zero, goal = new Vector3(0, 0, 7.3f); float t = 0, ang = 0, speed = .85f, min = 9; bool there = false;
            while (t < 40 && !there)
            {
                t += dt; Vector3 to = goal - pos, d; float b, hd; bool bl; s.EvaluateSteering(t, pos, 0, to, speed, true, null, null, out d, out b, out bl, out hd);
                float da = (float)Math.Atan2(d.x, d.z) - ang; while (da > Mathf.PI) da -= 2 * Mathf.PI; while (da < -Mathf.PI) da += 2 * Mathf.PI;
                ang += Mathf.Clamp(da, -3.67f * dt, 3.67f * dt); speed = .85f * b; pos = pos + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * (speed * dt);
                foreach (Collider c in Physics.World) { Vector3 p = new Vector3(pos.x, .3f, pos.z); min = Mathf.Min(min, (p - c.Nearest(p)).magnitude); }
                there = to.magnitude < .3f;
            }
            if (there) ok++; if (min < .2f) close++;
        }
        Physics.World.Clear(); Check("random rooms, seed " + seed, ok >= 180 && close <= 6, "arrived " + ok + "/" + n + ", closer than 0.2 m in " + close);
    }

    public static int Main()
    {
        Rooms(11); Rooms(12); Rooms(13);
        Slide(.2f, false); Slide(.6f, false); Slide(1.2f, false); Slide(1.0f, true); Slide(-.6f, false);
        float zl = 0, ly = 0, jump = 0;
        for (int i = 0; i <= 5000; i++) { float a, b; GaitMath.EvaluateFootCurve(i * .0025f, .9f, out a, out b); if (i > 0) jump = Mathf.Max(jump, Mathf.Max(Mathf.Abs(a - zl), Mathf.Abs(b - ly))); zl = a; ly = b; }
        Check("foot curve is continuous", jump < .01f, "largest step " + jump.ToString("F4"));

        Box(-.5f, .5f, 2, 3, .8f, new BoxCollider()); Walk("walks around a table", Vector3.zero, new Vector3(0, 0, 5), true);
        Box(-.5f, .5f, 2, 3, .5f, new BoxCollider()); Walk("walks around a low table, off-centre", new Vector3(.2f, 0, 0), new Vector3(.1f, 0, 5), true);
        Box(-2, 1, 2, 2.2f, 2, new BoxCollider()); Walk("walks around a wall end", Vector3.zero, new Vector3(0, 0, 5), true);
        Box(-2, -.6f, 2, 2.2f, 2, new BoxCollider()); Box(.6f, 2, 2, 2.2f, 2, new BoxCollider()); Walk("walks through a doorway", new Vector3(.5f, 0, 0), new Vector3(0, 0, 5), true);
        Box(-.5f, .5f, 2, 3, 2, new BoxCollider()); Box(.9f, 1.9f, 3.8f, 4.8f, 2, new BoxCollider()); Walk("two pieces of furniture", Vector3.zero, new Vector3(.8f, 0, 7), true);
        Box(-.8f, .8f, 2, 2.2f, 2, new BoxCollider()); Box(-.8f, -.6f, 0, 2, 2, new BoxCollider()); Box(.6f, .8f, 0, 2, 2, new BoxCollider()); Walk("dead end: stops, no contact", Vector3.zero, new Vector3(0, 0, 5), false);

        MeshCollider convex = new MeshCollider(); convex.convex = true;
        Overlap("overlapping box ahead is seen", new BoxCollider(), Vector3.forward, true);
        Overlap("can back out of overlap", new BoxCollider(), -Vector3.forward, false);
        Overlap("overlapping convex mesh is seen", convex, Vector3.forward, true);
        Overlap("overlapping non-convex mesh is seen", new MeshCollider(), Vector3.forward, true);
        Overlap("can back out of non-convex mesh", new MeshCollider(), -Vector3.forward, false);

        float st = (MotionBlend.SmoothStepPosition(Vector3.zero, new Vector3(9, 0, 0), 50, 1, false, true, 1f, .01f)).x / .01f;
        Check("lower limb cap is respected", Mathf.Abs(st - 1f) < .01f, st.ToString("F2") + " m/s");

        ReachSolver r = new ReachSolver(); Vector3 hip = new Vector3(0, .9f, 0), c2, sl; int ok = 0, tot = 0; float worstSlide = 0, maxJump = 0; bool band = true; Vector3 prev = Vector3.zero;
        for (int i = 0; i < 300; i++)
        {
            Vector3 tg = new Vector3(.1f, 1.2f, .1f + i * .005f); bool v = r.EvaluateFootTargetViability(1, hip, Vector3.forward, tg, out c2, out sl);
            float d = (tg - hip).magnitude; if (d > .5f && d < .81f) { tot++; if (v) ok++; }
            float after = (tg - hip - sl).magnitude; worstSlide = Mathf.Max(worstSlide, Mathf.Max(after - .8132f, .8003f - after));
            band &= c2.y >= 1.0899f && c2.y <= 1.4201f; if (i > 0) maxJump = Mathf.Max(maxJump, (c2 - prev).magnitude); prev = c2;
        }
        Check("normal foot targets are viable", ok == tot, ok + "/" + tot);
        Check("suggested hip slide reaches comfort window", worstSlide < .001f, "error " + worstSlide.ToString("F4") + " m");
        Check("clamped foot keeps height, no jumps", band && maxJump < .02f, "largest step " + maxJump.ToString("F3") + " m");

        r.EvaluateFootTargetViability(1, hip, Vector3.forward, new Vector3(0, 1.1f, -1), out c2, out sl);
        Check("hip slide for a target behind is the short way", sl.z < 0 && sl.z > -.3f, sl.z.ToString("F2") + " m");

        float lo, hi; r.EstimateSeatedFootBand(out lo, out hi);
        r.UpdateSkeletonMetrics(0, new Vector3(0, .5f, 0), new Vector3(0, .71f, 0), new Vector3(0, .86f, 0), new Vector3(0, 1.04f, 0), new Vector3(0, 1.16f, 0), .42f, .40f, .28f, .25f);
        bool agree = true; for (float y = .2f; y < 1.4f; y += .01f) agree &= (r.SelectViablePosture(y, true) == 1) == (y >= .71f && y <= 1.04f);
        Check("posture choice matches seated reach band", agree, "standing estimate " + lo.ToString("F2") + "-" + hi.ToString("F2") + " m");
        Check("posture choice does not depend on current posture", new ReachSolver().SelectViablePosture(.7f, false) == r.SelectViablePosture(.7f, false), "hand target at 0.70 m");
        r.UpdateSkeletonMetrics(0, new Vector3(0, .72f, 0), new Vector3(0, .93f, 0), new Vector3(0, 1.08f, 0), new Vector3(0, 1.26f, 0), new Vector3(0, 1.38f, 0), .42f, .40f, .28f, .25f, ReachSolver.PostureSeated);
        r.EstimateSeatedFootBand(out lo, out hi); Check("tall stool uses the live seated band", Mathf.Abs(lo - .93f) < .001f && Mathf.Abs(hi - 1.26f) < .001f, lo.ToString("F2") + "-" + hi.ToString("F2") + " m");
        r.UpdateSkeletonMetrics(0, new Vector3(0, .3f, 0), new Vector3(0, .32f, 0), new Vector3(0, .34f, 0), new Vector3(0, .36f, 0), new Vector3(0, .38f, 0), .42f, .40f, .28f, .25f, ReachSolver.PostureReclined);
        r.EstimateSeatedFootBand(out lo, out hi); Check("reclined still estimates a normal chair", Mathf.Abs(lo - .69f) < .001f && Mathf.Abs(hi - 1.02f) < .001f, lo.ToString("F2") + "-" + hi.ToString("F2") + " m");

        float a1 = MotionBlend.SmoothStepPosition(Vector3.zero, new Vector3(9, 0, 0), 50, .999f, false, true, 0, .01f).x, a2 = MotionBlend.SmoothStepPosition(Vector3.zero, new Vector3(9, 0, 0), 50, 1, false, true, 0, .01f).x;
        Check("no speed jump when takeover ends", Mathf.Abs(a2 - a1) / .01f < .05f, "jump " + (Mathf.Abs(a2 - a1) / .01f).ToString("F2") + " m/s");

        Lock("straight walk", .85f, 99, 0, 0, 8, 1); Lock("fast walk", 1.2f, 99, 0, 0, 8, 1); Lock("backward walk", -.5f, 99, 0, 0, 8, 1); Lock("slow walk", .2f, 99, 0, 0, 10, 1);
        Lock("walk, stop, settle", .85f, 3.1f, 0, 0, 6, 1); Lock("turn 90 on the spot, 120 deg/s", 0, 99, 90, 120, 4, 30); Lock("turn 180 on the spot, 120 deg/s", 0, 99, 180, 120, 5, 30); Lock("turn 180 on the spot, 210 deg/s", 0, 99, 180, 210, 5, 60);
        Lock("walk a 1 m circle", .85f, 99, -1, 48.7f, 8, 1); Lock("walk and turn 90", .85f, 99, 90, 210, 5, 60); LockReset();
        Legs(.70f); Legs(.82f); Legs(.95f); Reach();
        StartUp(1); StartUp(-1); Ankles(1); Ankles(-1); SideMesh(); SecondIgnore(); WideWall(); CrowdedBuffer();
        Console.WriteLine(fails == 0 ? "ALL PASSED" : fails + " FAILED"); return fails;
    }
}
