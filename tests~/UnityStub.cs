// Minimal stand-in for UnityEngine so src/ can be compiled and tested without Unity.
// Physics supports axis-aligned boxes only. Unity ignores folders ending in "~".
using System;
using System.Collections.Generic;
namespace UnityEngine
{
    public struct Vector3
    {
        public float x, y, z;
        public Vector3(float a, float b, float c) { x = a; y = b; z = c; }
        public static Vector3 zero { get { return new Vector3(0, 0, 0); } }
        public static Vector3 up { get { return new Vector3(0, 1, 0); } }
        public static Vector3 forward { get { return new Vector3(0, 0, 1); } }
        public float sqrMagnitude { get { return x * x + y * y + z * z; } }
        public float magnitude { get { return (float)Math.Sqrt(sqrMagnitude); } }
        public Vector3 normalized { get { float m = magnitude; return m > 1e-5f ? this / m : zero; } }
        public void Normalize() { this = normalized; }
        public static float Dot(Vector3 a, Vector3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
        public static Vector3 Cross(Vector3 a, Vector3 b) { return new Vector3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
        public static Vector3 Lerp(Vector3 a, Vector3 b, float t) { return a + (b - a) * Mathf.Clamp01(t); }
        public static Vector3 ProjectOnPlane(Vector3 v, Vector3 n) { return v - n * (Dot(v, n) / Dot(n, n)); }
        public static Vector3 operator +(Vector3 a, Vector3 b) { return new Vector3(a.x + b.x, a.y + b.y, a.z + b.z); }
        public static Vector3 operator -(Vector3 a, Vector3 b) { return new Vector3(a.x - b.x, a.y - b.y, a.z - b.z); }
        public static Vector3 operator -(Vector3 a) { return a * -1f; }
        public static Vector3 operator *(Vector3 a, float s) { return new Vector3(a.x * s, a.y * s, a.z * s); }
        public static Vector3 operator *(float s, Vector3 a) { return a * s; }
        public static Vector3 operator /(Vector3 a, float s) { return a * (1f / s); }
    }
    public struct Quaternion
    {
        public float x, y, z, w;
        public Quaternion(float a, float b, float c, float d) { x = a; y = b; z = c; w = d; }
        public static Quaternion Inverse(Quaternion q) { return new Quaternion(-q.x, -q.y, -q.z, q.w); }
        public static Quaternion AngleAxis(float d, Vector3 a) { a = a.normalized; return Axis(a.x, a.y, a.z, d); }
        public static Quaternion identity { get { return new Quaternion(0, 0, 0, 1); } }
        static Quaternion Axis(float x, float y, float z, float deg)
        { float h = deg * Mathf.Deg2Rad / 2, s = Mathf.Sin(h); return new Quaternion(x * s, y * s, z * s, Mathf.Cos(h)); }
        public static Quaternion Euler(float x, float y, float z) { return Axis(0, 1, 0, y) * Axis(1, 0, 0, x) * Axis(0, 0, 1, z); }
        public static Quaternion operator *(Quaternion a, Quaternion b)
        {
            return new Quaternion(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
        }
        public static Vector3 operator *(Quaternion q, Vector3 v)
        { Vector3 u = new Vector3(q.x, q.y, q.z); Vector3 t = 2f * Vector3.Cross(u, v); return v + q.w * t + Vector3.Cross(u, t); }
        // Compile-only: not covered by these tests.
        public static Quaternion Slerp(Quaternion a, Quaternion b, float t) { throw new NotImplementedException(); }
        public static Quaternion RotateTowards(Quaternion a, Quaternion b, float d) { throw new NotImplementedException(); }
        public static Quaternion LookRotation(Vector3 f, Vector3 u) { throw new NotImplementedException(); }
    }
    public static class Mathf
    {
        public const float PI = 3.14159274f; public const float Deg2Rad = PI / 180f;
        public static float Sin(float f) { return (float)Math.Sin(f); }
        public static float Cos(float f) { return (float)Math.Cos(f); }
        public const float Rad2Deg = 180f / PI;
        public static float Atan2(float a, float b) { return (float)Math.Atan2(a, b); }
        public static float Sqrt(float f) { return (float)Math.Sqrt(f); }
        public static float Acos(float f) { return (float)Math.Acos(f); }
        public static float Exp(float f) { return (float)Math.Exp(f); }
        public static float Pow(float a, float b) { return (float)Math.Pow(a, b); }
        public static float Abs(float f) { return Math.Abs(f); }
        public static float Max(float a, float b) { return a > b ? a : b; }
        public static float Min(float a, float b) { return a < b ? a : b; }
        public static float Clamp(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
        public static float Clamp01(float v) { return Clamp(v, 0, 1); }
        public static float Lerp(float a, float b, float t) { return a + (b - a) * Clamp01(t); }
        public static float Repeat(float t, float l) { return Clamp(t - (float)Math.Floor(t / l) * l, 0, l); }
        public static float MoveTowards(float a, float b, float d) { return Math.Abs(b - a) <= d ? b : a + Math.Sign(b - a) * d; }
    }
    public class Transform { public bool IsChildOf(Transform t) { return this == t; } }
    public struct Bounds { public Vector3 center; }
    public struct Ray { public Vector3 o, d; public Ray(Vector3 a, Vector3 b) { o = a; d = b; } }
    public struct RaycastHit { public Vector3 point, normal; public float distance; public Collider collider; }
    public enum QueryTriggerInteraction { Ignore }
    public class Collider
    {
        public Vector3 min, max; public bool enabled = true, isTrigger = false; public Transform transform = new Transform();
        public Bounds bounds { get { Bounds b = new Bounds(); b.center = (min + max) * 0.5f; return b; } }
        public Vector3 Nearest(Vector3 p) { return new Vector3(Mathf.Clamp(p.x, min.x, max.x), Mathf.Clamp(p.y, min.y, max.y), Mathf.Clamp(p.z, min.z, max.z)); }
        public virtual Vector3 ClosestPoint(Vector3 p) { return Nearest(p); }
        public bool Raycast(Ray r, out RaycastHit h, float range) { return Physics.Cast(r.o, 0.0005f, r.d, this, range, out h) && h.distance > 0; }
    }
    public class BoxCollider : Collider { }
    public class SphereCollider : Collider { }
    public class CapsuleCollider : Collider { }
    public class MeshCollider : Collider
    {
        public bool convex; public static int BadCalls;
        public override Vector3 ClosestPoint(Vector3 p) { if (!convex) { BadCalls++; return p; } return Nearest(p); }
    }
    public static class Physics
    {
        public static List<Collider> World = new List<Collider>(); public static int Casts;
        public static bool Cast(Vector3 o, float r, Vector3 d, Collider c, float range, out RaycastHit h)
        {
            h = new RaycastHit(); h.collider = c;
            float t = 0;
            for (int i = 0; i < 200 && t <= range; i++)
            {
                Vector3 p = o + d * t, q = c.Nearest(p); float gap = (p - q).magnitude - r;
                if (i == 0 && gap <= 0) { h.normal = -d; return true; }
                if (gap < 1e-4f) { h.distance = t; h.point = q; h.normal = (p - q).normalized; return true; }
                t += gap;
            }
            return false;
        }
        public static int SphereCastNonAlloc(Vector3 o, float r, Vector3 d, RaycastHit[] buf, float range, int mask, QueryTriggerInteraction q)
        {
            Casts++; int n = 0; RaycastHit h;
            for (int i = 0; i < World.Count && n < buf.Length; i++) if (Cast(o, r, d, World[i], range, out h)) buf[n++] = h;
            return n;
        }
    }
}
