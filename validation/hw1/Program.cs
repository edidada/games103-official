using System.Globalization;
using System.Reflection;
using System.Security.Cryptography;
using System.Text.Json;
using UnityEngine;

class Program
{
    static readonly BindingFlags Members = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
    static List<object> outcomes = new List<object>();
    static Dictionary<string, object> simulations = new Dictionary<string, object>();
    static int failed;
    static void Require(bool condition, string message) { if (!condition) throw new Exception(message); }
    static void Close(float actual, float expected, float tolerance = 2e-4f) => Require(float.IsFinite(actual) && MathF.Abs(actual - expected) <= tolerance, $"Expected {expected}, got {actual}");
    static void Close(Vector3 actual, Vector3 expected, float tolerance = 2e-4f) { Close(actual.x, expected.x, tolerance); Close(actual.y, expected.y, tolerance); Close(actual.z, expected.z, tolerance); }
    static T Get<T>(object target, string name) => (T)target.GetType().GetField(name, Members).GetValue(target);
    static void Set(object target, string name, object value) => target.GetType().GetField(name, Members).SetValue(target, value);
    static object Invoke(object target, string name, params object[] arguments) => target.GetType().GetMethod(name, Members).Invoke(target, arguments);
    static float QuaternionNorm(Quaternion orientation) => MathF.Sqrt(orientation.x * orientation.x + orientation.y * orientation.y + orientation.z * orientation.z + orientation.w * orientation.w);
    static Vector3[] Cuboid()
    {
        List<Vector3> vertices = new List<Vector3>();
        foreach (float horizontal in new[] { -0.3f, 0.3f })
        foreach (float vertical in new[] { -0.5f, 0.5f })
        foreach (float depth in new[] { -0.7f, 0.7f }) vertices.Add(new Vector3(horizontal, vertical, depth));
        return vertices.ToArray();
    }
    static Rigid_Bunny Body(Vector3[] vertices, Vector3 position)
    {
        Rigid_Bunny body = new Rigid_Bunny();
        body.filter.mesh.vertices = vertices;
        body.transform.position = position;
        Invoke(body, "Start");
        return body;
    }
    static void Test(string name, Action action)
    {
        try { action(); outcomes.Add(new { name, passed = true }); Console.WriteLine("PASS " + name); }
        catch (Exception exception)
        {
            Exception cause = exception is TargetInvocationException ? exception.InnerException : exception;
            failed++;
            outcomes.Add(new { name, passed = false, error = cause.ToString() });
            Console.WriteLine("FAIL " + name + " " + cause);
        }
    }
    static void AnalyticTests()
    {
        Test("adapter_column_rotation_inverse_and_mesh_value_semantics", () =>
        {
            Quaternion orientation = new Quaternion(0, 0, MathF.Sqrt(.5f), MathF.Sqrt(.5f));
            Matrix4x4 rotation = Matrix4x4.Rotate(orientation);
            Close(rotation.MultiplyVector(new Vector3(1, 0, 0)), new Vector3(0, 1, 0));
            Close((rotation.inverse * rotation).MultiplyVector(new Vector3(2, 3, 4)), new Vector3(2, 3, 4));
            Mesh mesh = new Mesh(); mesh.vertices = Cuboid();
            Vector3[] first = mesh.vertices; first[0].x = 100;
            Close(mesh.vertices[0].x, -.3f);
        });
        Test("unit_vertex_mass_and_anisotropic_reference_inertia", () =>
        {
            Rigid_Bunny body = Body(Cuboid(), new Vector3(0, .6f, 0));
            Close(Get<float>(body, "mass"), 8);
            Matrix4x4 inertia = Get<Matrix4x4>(body, "I_ref");
            Close(inertia[0, 0], 5.92f); Close(inertia[1, 1], 4.64f); Close(inertia[2, 2], 2.72f);
            Close(inertia[0, 1], 0); Close(inertia[1, 2], 0);
        });
        Test("unlaunched_spin_launch_gravity_and_reset", () =>
        {
            Rigid_Bunny body = Body(Cuboid(), new Vector3(0, 3, 0));
            Input.SetFrame(); Invoke(body, "Update");
            Close(body.transform.position, new Vector3(0, 3, 0));
            Close(Get<Vector3>(body, "v"), Vector3.zero);
            Require(body.transform.rotation.w < 1, "Unlaunched bunny did not rotate");
            Close(QuaternionNorm(body.transform.rotation), 1);
            Input.SetFrame("l"); Invoke(body, "Update");
            Vector3 expectedVelocity = new Vector3(5, 2 - 9.8f * .015f, 0) * .999f;
            Close(Get<Vector3>(body, "v"), expectedVelocity);
            Close(body.transform.position, new Vector3(0, 3, 0) + .015f * expectedVelocity);
            Input.SetFrame("r"); Invoke(body, "Update");
            Close(body.transform.position, new Vector3(0, .6f, 0));
            Close(Get<Vector3>(body, "v"), Vector3.zero);
            Require(!Get<bool>(body, "launched"), "Reset did not pause translation");
            Input.SetFrame();
        });
        Test("floor_impulse_restitution_and_angular_momentum", () =>
        {
            Rigid_Bunny body = Body(Cuboid(), new Vector3(0, .45f, 0));
            Vector3 beforeLinear = new Vector3(2, -3, 0), beforeAngular = new Vector3(.3f, .4f, .5f);
            Set(body, "v", beforeLinear); Set(body, "w", beforeAngular); Set(body, "friction", 0f);
            Invoke(body, "Collision_Impulse", Vector3.zero, new Vector3(0, 1, 0));
            Vector3 afterLinear = Get<Vector3>(body, "v"), afterAngular = Get<Vector3>(body, "w");
            Vector3 contactOffset = new Vector3(0, -.5f, 0);
            Close(afterLinear + Vector3.Cross(afterAngular, contactOffset), new Vector3(2.25f, 1.5f, -.15f));
            Vector3 impulse = 8 * (afterLinear - beforeLinear);
            Close(Get<Matrix4x4>(body, "I_ref").MultiplyVector(afterAngular - beforeAngular), Vector3.Cross(contactOffset, impulse));
        });
        Test("wall_response_and_departing_contacts", () =>
        {
            Rigid_Bunny body = Body(Cuboid(), new Vector3(1.8f, 2, 0));
            Set(body, "v", new Vector3(3, .5f, .2f)); Set(body, "w", Vector3.zero); Set(body, "friction", 0f);
            Invoke(body, "Collision_Impulse", new Vector3(2, 0, 0), new Vector3(-1, 0, 0));
            Close(Get<Vector3>(body, "v"), new Vector3(-1.5f, .5f, .2f));
            Close(Get<Vector3>(body, "w"), Vector3.zero);
            body.transform.position = new Vector3(0, .45f, 0);
            Set(body, "v", new Vector3(0, 2, 0));
            Invoke(body, "Collision_Impulse", Vector3.zero, new Vector3(0, 1, 0));
            Close(Get<Vector3>(body, "v"), new Vector3(0, 2, 0));
        });
        Test("friction_sticking_and_zero_tangent_finiteness", () =>
        {
            foreach (Vector3 incoming in new[] { new Vector3(2, -3, 0), new Vector3(0, -3, 0) })
            {
                Rigid_Bunny body = Body(Cuboid(), new Vector3(0, .45f, 0));
                Set(body, "v", incoming); Set(body, "w", Vector3.zero); Set(body, "friction", 100f);
                Invoke(body, "Collision_Impulse", Vector3.zero, new Vector3(0, 1, 0));
                Vector3 contact = Get<Vector3>(body, "v") + Vector3.Cross(Get<Vector3>(body, "w"), new Vector3(0, -.5f, 0));
                Close(contact, new Vector3(0, 1.5f, 0));
            }
        });
        Test("provided_polar_rotation_and_shape_projection_velocity", () =>
        {
            Rigid_Bunny_by_Shape_Matching body = new Rigid_Bunny_by_Shape_Matching();
            body.filter.mesh.vertices = Cuboid(); body.transform.position = new Vector3(0, 2, 0);
            Invoke(body, "Start");
            Matrix4x4 expected = Matrix4x4.Rotate(new Quaternion(.2f, 0, 0, MathF.Sqrt(.96f)));
            Matrix4x4 stretch = Matrix4x4.identity; stretch[0, 0] = .7f; stretch[1, 1] = 1.3f; stretch[2, 2] = .9f;
            Matrix4x4 actual = (Matrix4x4)Invoke(body, "Get_Rotation", expected * stretch);
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++) Close(actual[row, column], expected[row, column], 2e-3f);
            Vector3[] previous = (Vector3[])Get<Vector3[]>(body, "X").Clone();
            Vector3[] rest = Get<Vector3[]>(body, "Q");
            Vector3 center = new Vector3(.1f, 2, .2f);
            Invoke(body, "Update_Mesh", center, expected, 10f);
            Vector3[] projected = Get<Vector3[]>(body, "X"), velocities = Get<Vector3[]>(body, "V");
            for (int index = 0; index < rest.Length; index++)
            {
                Close(projected[index], expected.MultiplyVector(rest[index]) + center);
                Close(velocities[index], new Vector3(4, 0, 0) + 10 * (projected[index] - previous[index]));
            }
        });
    }

    static void SimulateFullMesh(string mode, Vector3[] vertices, string output)
    {
        MonoBehaviour body = mode == "rigid" ? new Rigid_Bunny() : new Rigid_Bunny_by_Shape_Matching();
        body.filter.mesh.vertices = vertices;
        body.transform.position = new Vector3(0, .6f, 0);
        body.transform.rotation = new Quaternion(.6427876f, 0, 0, .7660445f);
        Invoke(body, "Start");
        using StreamWriter trace = new StreamWriter(Path.Combine(output, mode + "-trajectory.csv"));
        trace.WriteLine("step,time,center_x,center_y,center_z,min_vertex_y,max_vertex_x,quaternion_norm,max_pair_distance_error");
        float minimum = float.PositiveInfinity, maximum = float.NegativeInfinity, maximumShapeError = 0;
        for (int step = 0; step < 360; step++)
        {
            Input.SetFrame(step == 0 ? new[] { "l" } : Array.Empty<string>());
            Invoke(body, "Update");
            Matrix4x4 rotation = Matrix4x4.Rotate(body.transform.rotation);
            Vector3[] points = mode == "rigid" ? vertices.Select(vertex => rotation.MultiplyVector(vertex) + body.transform.position).ToArray() : Get<Vector3[]>(body, "X");
            Vector3 center = mode == "rigid" ? body.transform.position : points.Aggregate(Vector3.zero, (total, vertex) => total + vertex) / points.Length;
            float bottom = points.Min(vertex => vertex.y), right = points.Max(vertex => vertex.x);
            float shapeError = 0;
            for (int sample = 0; sample < 32; sample++)
            {
                int first = sample * 773 % vertices.Length, second = (sample * 991 + 17) % vertices.Length;
                shapeError = MathF.Max(shapeError, MathF.Abs((points[first] - points[second]).magnitude - (vertices[first] - vertices[second]).magnitude));
            }
            float norm = QuaternionNorm(body.transform.rotation);
            Require(float.IsFinite(bottom) && float.IsFinite(right) && float.IsFinite(center.x) && float.IsFinite(center.y) && float.IsFinite(center.z), "Nonfinite full-mesh state");
            Close(norm, 1, 1e-3f);
            Require(shapeError < .005f, "Rigid distances drifted during full-mesh simulation");
            minimum = MathF.Min(minimum, bottom); maximum = MathF.Max(maximum, right); maximumShapeError = MathF.Max(maximumShapeError, shapeError);
            trace.WriteLine($"{step + 1},{(step + 1) * .015f},{center.x},{center.y},{center.z},{bottom},{right},{norm},{shapeError}");
        }
        Input.SetFrame();
        Require(minimum > -.15f && maximum < 2.15f, "Discrete plane penetration exceeded the stated numerical check tolerance");
        simulations[mode] = new { frames = 360, timestep = .015f, input_vertices = vertices.Length,
            minimum_vertex_y = minimum, maximum_vertex_x = maximum, maximum_pair_distance_error = maximumShapeError,
            input_interpretation = "All raw original OBJ positions; this is not Unity importer coordinate conversion or vertex splitting." };
    }

    static int Main(string[] arguments)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        string output = arguments[0]; Directory.CreateDirectory(output);
        Vector3[] vertices = File.ReadLines(arguments[1]).Where(line => line.StartsWith("v ")).Select(line =>
        {
            string[] fields = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
            return new Vector3(float.Parse(fields[1], CultureInfo.InvariantCulture), float.Parse(fields[2], CultureInfo.InvariantCulture), float.Parse(fields[3], CultureInfo.InvariantCulture));
        }).ToArray();
        Require(vertices.Length == 29416, "Original full OBJ vertex count changed");
        AnalyticTests();
        Test("full_original_obj_rigid_360_frames", () => SimulateFullMesh("rigid", vertices, output));
        Test("full_original_obj_shape_matching_360_frames", () => SimulateFullMesh("shape-matching", vertices, output));
        object summary = new { source_sha = Environment.GetEnvironmentVariable("GITHUB_SHA"), passed = outcomes.Count - failed,
            failed, outcomes, simulations, original_obj_sha256 = Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(arguments[1]))).ToLowerInvariant(),
            execution_backend = ".NET8 with an explicit Unity math/component test adapter; the exact submitted C# component files are compiled.",
            unity_engine_executed = false, unity_editor_import_verified = false, formal_submission = false,
            limitation = "The adapter does not render, import Unity assets, or validate Unity event dispatch, mesh normals, bounds or scene interaction." };
        File.WriteAllText(Path.Combine(output, "numerical-summary.json"), JsonSerializer.Serialize(summary, new JsonSerializerOptions { WriteIndented = true }));
        return failed == 0 ? 0 : 1;
    }
}
