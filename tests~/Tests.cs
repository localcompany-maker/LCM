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

    static void Box(float x0, float x1, float z0, float z1, float h, Collider c)
    { c.min = new Vector3(x0, 0, z0); c.max = new Vector3(x1, h, z1); Physics.World.Add(c); }

    // Walk to a goal; the heading turns at 240 deg/s, movement follows the heading.
    static void Walk(string name, Vector3 pos, Vector3 goal, bool expectArrive)
    {
        ObstacleSteer s = new ObstacleSteer(); float dt = 1f / 90, t = 0, min = 9, ang = (float)Math.Atan2(goal.x - pos.x, goal.z - pos.z), turn = 0; int flips = 0, lastSign = 0;
        Physics.Casts = 0; bool arrived = false; float speed = 1.2f;
        for (int i = 0; i < 90 * 30 && !arrived; i++)
        {
            t += dt; Vector3 d, to = goal - pos; float b, hd; bool bl;
            s.EvaluateSteering(t, pos, 0, to, speed, true, null, null, out d, out b, out bl, out hd);
            float da = (float)Math.Atan2(d.x, d.z) - ang; while (da > Mathf.PI) da -= 2 * Mathf.PI; while (da < -Mathf.PI) da += 2 * Mathf.PI;
            float step = Mathf.Clamp(da, -4.19f * dt, 4.19f * dt); ang += step; turn += Mathf.Abs(step);
            int sg = Mathf.Abs(da) > .2f ? Math.Sign(da) : 0; if (sg != 0) { if (lastSign != 0 && sg != lastSign) flips++; lastSign = sg; }
            speed = 1.2f * b; pos = pos + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * (speed * dt);
            foreach (Collider c in Physics.World) { Vector3 p = new Vector3(pos.x, .3f, pos.z); min = Mathf.Min(min, (p - c.Nearest(p)).magnitude); }
            arrived = to.magnitude < .3f;
        }
        Check(name, arrived == expectArrive && min > .1f, (arrived ? "arrived" : "stopped") + " t=" + t.ToString("F1") + "s, closest " + min.ToString("F2") + " m, turned " + (turn * 57.3f).ToString("F0") + " deg, reversals " + flips + ", casts/s " + (Physics.Casts / t).ToString("F0"));
        Physics.World.Clear();
    }

    static void Overlap(string name, Collider c, Vector3 dir, bool expectHit)
    {
        Box(-1, 1, .1f, .5f, 2, c); MeshCollider.BadCalls = 0; Vector3 p, n; float d; Collider hc;
        bool hit = new ObstacleSteer().ProbeForward3Height(Vector3.zero, 0, dir, 1.15f, null, null, out p, out n, out d, out hc);
        Check(name, hit == expectHit && MeshCollider.BadCalls == 0, "hit " + hit + ", unsupported calls " + MeshCollider.BadCalls); Physics.World.Clear();
    }

    public static int Main()
    {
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

        float lo, hi; r.EstimateSeatedFootBand(out lo, out hi);
        r.UpdateSkeletonMetrics(0, new Vector3(0, .5f, 0), new Vector3(0, .71f, 0), new Vector3(0, .86f, 0), new Vector3(0, 1.04f, 0), new Vector3(0, 1.16f, 0), .42f, .40f, .28f, .25f);
        bool agree = true; for (float y = .2f; y < 1.4f; y += .01f) agree &= (r.SelectViablePosture(y, true) == 1) == (y >= .71f && y <= 1.04f);
        Check("posture choice matches seated reach band", agree, "standing estimate " + lo.ToString("F2") + "-" + hi.ToString("F2") + " m");
        Console.WriteLine(fails == 0 ? "ALL PASSED" : fails + " FAILED"); return fails;
    }
}
