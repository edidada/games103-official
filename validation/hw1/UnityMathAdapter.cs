using NMatrix = System.Numerics.Matrix4x4;
using NQuaternion = System.Numerics.Quaternion;

namespace UnityEngine
{
    public struct Vector2
    {
        public float x, y;
        public Vector2(float first, float second) { x=first; y=second; }
        public static implicit operator Vector2(Vector3 vector) => new Vector2(vector.x, vector.y);
    }

    public struct Vector3
    {
        public float x, y, z;
        public Vector3(float first, float second, float third) { x = first; y = second; z = third; }
        public Vector3(float first, float second) : this(first, second, 0) { }
        public static Vector3 zero => new Vector3(0, 0, 0);
        public float sqrMagnitude => x * x + y * y + z * z;
        public float magnitude => MathF.Sqrt(sqrMagnitude);
        public Vector3 normalized => magnitude > 1e-8f ? this / magnitude : zero;
        public float this[int index]
        {
            get => index == 0 ? x : index == 1 ? y : index == 2 ? z : throw new IndexOutOfRangeException();
            set { if (index == 0) x = value; else if (index == 1) y = value; else if (index == 2) z = value; else throw new IndexOutOfRangeException(); }
        }
        public static float Dot(Vector3 left, Vector3 right) => left.x * right.x + left.y * right.y + left.z * right.z;
        public static Vector3 Cross(Vector3 left, Vector3 right) => new Vector3(left.y * right.z - left.z * right.y,
            left.z * right.x - left.x * right.z, left.x * right.y - left.y * right.x);
        public static Vector3 operator +(Vector3 left, Vector3 right) => new Vector3(left.x + right.x, left.y + right.y, left.z + right.z);
        public static Vector3 operator -(Vector3 left, Vector3 right) => new Vector3(left.x - right.x, left.y - right.y, left.z - right.z);
        public static Vector3 operator -(Vector3 value) => value * -1;
        public static Vector3 operator *(Vector3 value, float scale) => new Vector3(value.x * scale, value.y * scale, value.z * scale);
        public static Vector3 operator *(float scale, Vector3 value) => value * scale;
        public static Vector3 operator /(Vector3 value, float divisor) => value * (1 / divisor);
    }

    public struct Quaternion
    {
        public float x, y, z, w;
        public Quaternion(float first, float second, float third, float fourth) { x = first; y = second; z = third; w = fourth; }
        public static Quaternion identity => new Quaternion(0, 0, 0, 1);
        public static Quaternion operator *(Quaternion left, Quaternion right)
        {
            NQuaternion product = new NQuaternion(left.x, left.y, left.z, left.w) * new NQuaternion(right.x, right.y, right.z, right.w);
            return new Quaternion(product.X, product.Y, product.Z, product.W);
        }
    }

    public struct Matrix4x4
    {
        NMatrix values;
        Matrix4x4(NMatrix matrix) { values = matrix; }
        public static Matrix4x4 zero => new Matrix4x4();
        public static Matrix4x4 identity => new Matrix4x4(NMatrix.Identity);
        public float this[int row, int column]
        {
            get
            {
                if (row < 0 || row > 3 || column < 0 || column > 3) throw new IndexOutOfRangeException();
                return (row * 4 + column) switch
                {
                    0 => values.M11, 1 => values.M12, 2 => values.M13, 3 => values.M14,
                    4 => values.M21, 5 => values.M22, 6 => values.M23, 7 => values.M24,
                    8 => values.M31, 9 => values.M32, 10 => values.M33, 11 => values.M34,
                    12 => values.M41, 13 => values.M42, 14 => values.M43, 15 => values.M44,
                    _ => throw new IndexOutOfRangeException()
                };
            }
            set
            {
                if (row < 0 || row > 3 || column < 0 || column > 3) throw new IndexOutOfRangeException();
                switch (row * 4 + column)
                {
                    case 0: values.M11 = value; break; case 1: values.M12 = value; break;
                    case 2: values.M13 = value; break; case 3: values.M14 = value; break;
                    case 4: values.M21 = value; break; case 5: values.M22 = value; break;
                    case 6: values.M23 = value; break; case 7: values.M24 = value; break;
                    case 8: values.M31 = value; break; case 9: values.M32 = value; break;
                    case 10: values.M33 = value; break; case 11: values.M34 = value; break;
                    case 12: values.M41 = value; break; case 13: values.M42 = value; break;
                    case 14: values.M43 = value; break; case 15: values.M44 = value; break;
                }
            }
        }
        public Matrix4x4 transpose => new Matrix4x4(NMatrix.Transpose(values));
        public Matrix4x4 inverse => NMatrix.Invert(values, out NMatrix inverted) ? new Matrix4x4(inverted) : zero;
        public static Matrix4x4 Rotate(Quaternion rotation) => new Matrix4x4(NMatrix.Transpose(
            NMatrix.CreateFromQuaternion(new NQuaternion(rotation.x, rotation.y, rotation.z, rotation.w))));
        public static Matrix4x4 operator *(Matrix4x4 left, Matrix4x4 right) => new Matrix4x4(left.values * right.values);
        public Vector3 MultiplyVector(Vector3 vector) => new Vector3(
            values.M11 * vector.x + values.M12 * vector.y + values.M13 * vector.z,
            values.M21 * vector.x + values.M22 * vector.y + values.M23 * vector.z,
            values.M31 * vector.x + values.M32 * vector.y + values.M33 * vector.z);
    }

    public static class Mathf
    {
        public static float Sqrt(float value) => MathF.Sqrt(value);
        public static float Acos(float value) => MathF.Acos(value);
        public static float Cos(float value) => MathF.Cos(value);
        public static float Abs(float value) => MathF.Abs(value);
        // UnityCsReference/Runtime/Export/Math/Mathf.cs uses comparison selection.
        // Unlike MathF.Max, a NaN in the first argument selects the second one.
        public static float Max(float left, float right) => left > right ? left : right;
    }

    public class Mesh
    {
        Vector3[] storage = Array.Empty<Vector3>();
        public Vector3[] vertices { get => (Vector3[])storage.Clone(); set => storage = (Vector3[])value.Clone(); }
        public int[] triangles { get; set; } = Array.Empty<int>();
        public Vector2[] uv { get; set; } = Array.Empty<Vector2>();
        public void Clear() { storage=Array.Empty<Vector3>(); triangles=Array.Empty<int>(); uv=Array.Empty<Vector2>(); }
        public void RecalculateNormals() { }
        public void RecalculateBounds() { }
    }
    public class MeshFilter { public Mesh mesh = new Mesh(); }
    public class Transform
    {
        public Vector3 position = Vector3.zero;
        public Quaternion rotation = Quaternion.identity;
        public Vector3 localScale = new Vector3(1,1,1);
        public Vector3 lossyScale => localScale; // No hierarchy in the numerical fixture.
        public Vector3 TransformPoint(Vector3 point) => position+Matrix4x4.Rotate(rotation).MultiplyVector(
            new Vector3(point.x*localScale.x,point.y*localScale.y,point.z*localScale.z));
        public Vector3 InverseTransformPoint(Vector3 point) => InverseTransformVector(point-position);
        public Vector3 InverseTransformVector(Vector3 vector)
        {
            Vector3 local=Matrix4x4.Rotate(rotation).transpose.MultiplyVector(vector);
            return new Vector3(local.x/localScale.x,local.y/localScale.y,local.z/localScale.z);
        }
    }
    public class GameObject
    {
        public Transform transform = new Transform();
        readonly Dictionary<Type,object> components = new Dictionary<Type,object>();
        public T GetComponent<T>() where T:class => components.Values.OfType<T>().FirstOrDefault();
        public void SetComponent<T>(T component) where T:class { components[typeof(T)]=component; }
        static Dictionary<string, GameObject> objects = new Dictionary<string, GameObject>();
        public static GameObject Find(string name) => objects.TryGetValue(name,out GameObject value) ? value : null;
        public static GameObject SetObject(string name, Vector3 position)
        {
            GameObject value=new GameObject(); value.transform.position=position; objects[name]=value; return value;
        }
    }
    public class MonoBehaviour
    {
        public Transform transform = new Transform();
        public MeshFilter filter = new MeshFilter();
        public T GetComponent<T>() => typeof(T) == typeof(MeshFilter) ? (T)(object)filter : throw new NotSupportedException();
    }
    public enum KeyCode { Space }
    public static class Input
    {
        static HashSet<string> pressed = new HashSet<string>();
        public static bool GetKeyDown(string key) => pressed.Contains(key);
        public static bool GetKeyDown(KeyCode key) => pressed.Contains(key.ToString());
        public static bool GetMouseButtonDown(int button) => throw new NotSupportedException("Numerical adapter does not execute mouse input.");
        public static bool GetMouseButtonUp(int button) => throw new NotSupportedException("Numerical adapter does not execute mouse input.");
        public static Vector3 mousePosition => throw new NotSupportedException("Numerical adapter does not execute mouse input.");
        public static void SetFrame(params string[] keys) { pressed.Clear(); foreach (string key in keys) pressed.Add(key); }
    }
}
