// Analytic geometry for numerical tests only. This is not Unity Physics/PhysX.
namespace UnityEngine
{
    public struct Bounds
    {
        public Vector3 center,size;
        public Bounds(Vector3 middle,Vector3 dimensions) { center=middle; size=dimensions; }
        public Vector3 min => center-.5f*size;
        public Vector3 max => center+.5f*size;
    }
    public struct Ray
    {
        public Vector3 origin,direction;
        public Ray(Vector3 start,Vector3 heading) { origin=start; direction=heading.normalized; }
    }
    public struct RaycastHit { public Vector3 point; public float distance; }
    public abstract class Collider
    {
        public Transform transform=new Transform();
        public bool enabled=true;
        public abstract Bounds bounds { get; }
        public abstract bool Raycast(Ray ray,out RaycastHit hit,float maximumDistance);
    }
    public class BoxCollider:Collider
    {
        public Vector3 size=new Vector3(1,1,1),center=Vector3.zero;
        public override Bounds bounds
        {
            get {
                Vector3 low=new Vector3(float.PositiveInfinity,float.PositiveInfinity,float.PositiveInfinity);
                Vector3 high=new Vector3(float.NegativeInfinity,float.NegativeInfinity,float.NegativeInfinity);
                for(int corner=0;corner<8;corner++) {
                    Vector3 point=transform.TransformPoint(center+.5f*new Vector3((corner&1)==0?-size.x:size.x,(corner&2)==0?-size.y:size.y,(corner&4)==0?-size.z:size.z));
                    for(int axis=0;axis<3;axis++) { low[axis]=MathF.Min(low[axis],point[axis]); high[axis]=MathF.Max(high[axis],point[axis]); }
                }
                return new Bounds(.5f*(low+high),high-low);
            }
        }
        public override bool Raycast(Ray ray,out RaycastHit hit,float maximumDistance)
        {
            hit=new RaycastHit(); if(!enabled) return false;
            Vector3 origin=transform.InverseTransformPoint(ray.origin),direction=transform.InverseTransformVector(ray.direction);
            Vector3 low=center-.5f*size,high=center+.5f*size;
            if(origin.x>=low.x&&origin.x<=high.x&&origin.y>=low.y&&origin.y<=high.y&&origin.z>=low.z&&origin.z<=high.z) return false;
            float near=0,far=maximumDistance;
            for(int axis=0;axis<3;axis++) {
                if(MathF.Abs(direction[axis])<1e-10f) { if(origin[axis]<low[axis]||origin[axis]>high[axis]) return false; continue; }
                float entry=(low[axis]-origin[axis])/direction[axis],exit=(high[axis]-origin[axis])/direction[axis];
                if(entry>exit) (entry,exit)=(exit,entry);
                near=MathF.Max(near,entry); far=MathF.Min(far,exit); if(far<near) return false;
            }
            hit.point=ray.origin+near*ray.direction; hit.distance=near; return true;
        }
    }
    public static class Physics { public static void SyncTransforms() { } } // Geometry is evaluated directly on each query.
    public static class Random
    {
        static System.Random generator=new System.Random(1034);
        public static void InitState(int seed) { generator=new System.Random(seed); }
        public static int Range(int low,int high) => generator.Next(low,high);
        public static float Range(float low,float high) => low+(high-low)*(float)generator.NextDouble();
    }
    public class Camera
    {
        public static Camera main => throw new NotSupportedException("Numerical adapter does not execute a camera.");
        public Ray ScreenPointToRay(Vector3 point) => throw new NotSupportedException();
        public Vector3 WorldToScreenPoint(Vector3 point) => throw new NotSupportedException();
        public Vector3 ScreenToWorldPoint(Vector3 point) => throw new NotSupportedException();
    }
}
