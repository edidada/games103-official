using System.Globalization;
using System.Reflection;
using System.Text.Json;
using UnityEngine;

class Program
{
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
    static readonly Vector3 OriginalSphere = new Vector3(4.5f,-5.4133186f,13.875066f);
    static readonly List<object> Outcomes = new List<object>();
    static readonly Dictionary<string,object> Simulations = new Dictionary<string,object>();
    static readonly Dictionary<string,object> Diagnostics = new Dictionary<string,object>();
    static string Output;
    static int Failures;
    static void Main(string[] args)
    {
        CultureInfo.CurrentCulture=CultureInfo.InvariantCulture;
        Output=args[0]; Directory.CreateDirectory(Output);
        Check("original_grid_topology_rest_lengths_and_zero_velocity",Topology);
        Check("implicit_gradient_independent_double_energy_finite_differences",Gradient);
        Check("implicit_free_fall_damping_velocity_correction_and_fixed_vertices",ImplicitFreeFall);
        Check("chebyshev_and_plain_32_iteration_objective_reduction",Chebyshev);
        Check("pbd_jacobi_simultaneous_projection_and_velocity_correction",Jacobi);
        Check("pbd_damping_gravity_and_fixed_vertices",PbdFreeFall);
        Check("both_sphere_projection_impulse_center_fallback_and_fixed_vertices",Sphere);
        Check("collapsed_edges_remain_finite_in_both_solvers",CollapsedEdges);
        foreach (Type type in new[]{typeof(implicit_model),typeof(PBD_model)})
        foreach (bool moving in new[]{false,true})
            Check(type.Name+(moving?"_moving_sphere_360_frames":"_original_scene_sphere_360_frames"),
                ()=>Simulate(type,moving));
        File.WriteAllText(Path.Combine(Output,"numerical-summary.json"),JsonSerializer.Serialize(new {
            source_sha=Environment.GetEnvironmentVariable("GITHUB_SHA"),passed=Outcomes.Count-Failures,
            failed=Failures,outcomes=Outcomes,simulations=Simulations,diagnostics=Diagnostics,
            execution_backend=".NET8 compiles the exact submitted C# components with the explicitly separate Unity math/component adapter.",
            unity_engine_executed=false,unity_editor_import_verified=false,formal_submission=false,
            limitation="Does not validate Unity mesh upload, event dispatch, rendering, camera/mouse dragging or resource import; moving-sphere path is a deterministic numerical test input."
        },new JsonSerializerOptions{WriteIndented=true})+"\n");
        if (Failures>0) Environment.Exit(1);
    }
    static void Check(string name,Action action)
    {
        try { action(); Outcomes.Add(new{name,passed=true}); Console.WriteLine("PASS "+name); }
        catch (Exception e) {
            Failures++; Outcomes.Add(new{name,passed=false,error=e.ToString()}); Console.WriteLine("FAIL "+name+" "+e);
        }
    }
    static void Assert(bool condition,string message) { if(!condition) throw new Exception(message); }
    static void Near(float actual,float expected,float tolerance,string message) =>
        Assert(float.IsFinite(actual)&&MathF.Abs(actual-expected)<=tolerance,$"{message}: {actual} != {expected}");
    static void Near(Vector3 actual,Vector3 expected,float tolerance,string message) {
        Near(actual.x,expected.x,tolerance,message+" x"); Near(actual.y,expected.y,tolerance,message+" y"); Near(actual.z,expected.z,tolerance,message+" z");
    }
    static T Field<T>(object target,string name) => (T)target.GetType().GetField(name,Private).GetValue(target);
    static void Set(object target,string name,object value) => target.GetType().GetField(name,Private).SetValue(target,value);
    static void Call(object target,string name,params object[] args) {
        try { target.GetType().GetMethod(name,Private).Invoke(target,args); }
        catch(TargetInvocationException e) { throw e.InnerException??e; }
    }
    static MonoBehaviour Create(Type type) {
        GameObject.SetObject("Sphere",OriginalSphere);
        var component=(MonoBehaviour)Activator.CreateInstance(type); Call(component,"Start"); return component;
    }
    static void Topology() {
        foreach(Type type in new[]{typeof(implicit_model),typeof(PBD_model)}) {
            var c=Create(type); var mesh=c.filter.mesh; var x=mesh.vertices;
            Assert(x.Length==441 && mesh.uv.Length==441 && mesh.triangles.Length==2400,"original resolution changed");
            var e=Field<int[]>(c,"E"); var l=Field<float[]>(c,"L");
            Assert(l.Length==1240&&e.Length==2480,"original triangle edge topology changed");
            var unique=new HashSet<(int,int)>(); int diagonal=0;
            for(int i=0;i<l.Length;i++) {
                Assert(e[2*i]<e[2*i+1]&&unique.Add((e[2*i],e[2*i+1])),"not unique canonical edges");
                float rest=(x[e[2*i]]-x[e[2*i+1]]).magnitude;
                Near(l[i],rest,1e-6f,"rest length");
                if(rest>.6f) diagonal++;
            }
            Assert(diagonal==400,"triangle diagonals missing");
            Near(x[0],new Vector3(5,0,5),0,"anchor0"); Near(x[20],new Vector3(-5,0,5),0,"anchor20");
            foreach(var v in Field<Vector3[]>(c,"V")) Near(v,Vector3.zero,0,"initial velocity");
        }
    }
    // Independent scalar energy evaluated in double precision; no implementation gradient is reused.
    static double Energy(implicit_model c,Vector3[] x,Vector3[] hat) {
        double mass=Field<float>(c,"mass"),dt=Field<float>(c,"t"),k=Field<float>(c,"spring_k"),value=0;
        for(int i=0;i<x.Length;i++) {
            double dx=(double)x[i].x-hat[i].x,dy=(double)x[i].y-hat[i].y,dz=(double)x[i].z-hat[i].z;
            value+=.5*mass/(dt*dt)*(dx*dx+dy*dy+dz*dz)+mass*9.8*x[i].y;
        }
        int[] edges=Field<int[]>(c,"E"); float[] lengths=Field<float[]>(c,"L");
        for(int e=0;e<lengths.Length;e++) {
            Vector3 a=x[edges[2*e]],b=x[edges[2*e+1]];
            double dx=(double)a.x-b.x,dy=(double)a.y-b.y,dz=(double)a.z-b.z;
            double stretch=Math.Sqrt(dx*dx+dy*dy+dz*dz)-lengths[e]; value+=.5*k*stretch*stretch;
        }
        return value;
    }
    static void Gradient() {
        var c=(implicit_model)Create(typeof(implicit_model)); var x=c.filter.mesh.vertices;
        var hat=(Vector3[])x.Clone(); var random=new Random(234);
        for(int i=0;i<x.Length;i++) x[i]+=new Vector3((float)random.NextDouble()*.08f,(float)random.NextDouble()*.1f,(float)random.NextDouble()*.08f);
        Set(c,"mass",2.3f); Set(c,"spring_k",1700f);
        var g=new Vector3[x.Length]; Call(c,"Get_Gradient",x,hat,Field<float>(c,"t"),g);
        double maxAbsolute=0,maxRelative=0;
        foreach(int i in new[]{0,1,20,21,42,85,210,219,300,439,440})
        for(int axis=0;axis<3;axis++) {
            Vector3 saved=x[i]; x[i][axis]=saved[axis]+.002f; double high=Energy(c,x,hat),highX=x[i][axis];
            x[i][axis]=saved[axis]-.002f; double low=Energy(c,x,hat),lowX=x[i][axis]; x[i]=saved;
            double oracle=(high-low)/(highX-lowX),error=Math.Abs(oracle-g[i][axis]);
            maxAbsolute=Math.Max(maxAbsolute,error); maxRelative=Math.Max(maxRelative,error/Math.Max(1,Math.Abs(oracle)));
            Assert(error<.15+.002*Math.Abs(oracle),$"energy derivative vertex={i} axis={axis}: {g[i][axis]} vs {oracle}");
        }
        Diagnostics["gradient"]=new{coordinates=33,max_absolute_error=maxAbsolute,max_relative_error=maxRelative};
    }
    static void ImplicitFreeFall() {
        var c=(implicit_model)Create(typeof(implicit_model)); var before=c.filter.mesh.vertices;
        Set(c,"spring_k",0f); Set(c,"rho",0f);
        var v=Field<Vector3[]>(c,"V"); v[210]=new Vector3(1,2,-3);
        float dt=Field<float>(c,"t"); Call(c,"Update"); var after=c.filter.mesh.vertices;
        Vector3 expectedV=new Vector3(.99f,1.98f,-2.97f)+dt*new Vector3(0,-9.8f,0);
        Near(after[210],before[210]+dt*expectedV,2e-6f,"implicit free fall");
        Near(v[210],expectedV,8e-6f,"implicit corrected velocity");
        Near(after[0],before[0],0,"implicit anchor0"); Near(after[20],before[20],0,"implicit anchor20");
    }
    static void Chebyshev() {
        var accelerated=(implicit_model)Create(typeof(implicit_model)); var plain=(implicit_model)Create(typeof(implicit_model)); Set(plain,"rho",0f);
        var initial=accelerated.filter.mesh.vertices; double before=Energy(accelerated,initial,initial);
        Call(accelerated,"Update"); Call(plain,"Update");
        double acceleratedEnergy=Energy(accelerated,accelerated.filter.mesh.vertices,initial),plainEnergy=Energy(plain,plain.filter.mesh.vertices,initial);
        Assert(double.IsFinite(acceleratedEnergy)&&acceleratedEnergy<before,"accelerated objective did not decrease");
        Assert(double.IsFinite(plainEnergy)&&plainEnergy<before,"plain objective did not decrease");
        Diagnostics["chebyshev_32_iterations"]=new{initial_objective=before,accelerated_objective=acceleratedEnergy,plain_objective=plainEnergy,
            note="One original-grid first-step comparison; no universal convergence/speedup claim."};
    }
    static void Jacobi() {
        var c=(PBD_model)Create(typeof(PBD_model)); float dt=Field<float>(c,"t");
        c.filter.mesh.vertices=new[]{new Vector3(0,0,0),new Vector3(2,0,0),new Vector3(7,0,0),new Vector3(11,0,0)};
        Set(c,"E",new[]{0,1,1,2}); Set(c,"L",new[]{1f,2f}); Set(c,"V",new Vector3[4]);
        Call(c,"Strain_Limiting"); var after=c.filter.mesh.vertices; var v=Field<Vector3[]>(c,"V");
        Near(after[0],Vector3.zero,0,"Jacobi fixed point");
        Near(after[1].x,5.4f/2.2f,1e-6f,"Jacobi simultaneous center");
        Near(after[2].x,5.75f,1e-6f,"Jacobi simultaneous right");
        Near(after[3].x,11,2e-6f,"isolated vertex");
        Near(v[1].x,(after[1].x-2)/dt,1e-5f,"Jacobi corrected center velocity");
        Near(v[2].x,(after[2].x-7)/dt,1e-5f,"Jacobi corrected right velocity");
    }
    static void PbdFreeFall() {
        var c=(PBD_model)Create(typeof(PBD_model)); var before=c.filter.mesh.vertices;
        Set(c,"E",Array.Empty<int>()); Set(c,"L",Array.Empty<float>());
        var v=Field<Vector3[]>(c,"V"); v[210]=new Vector3(1,2,-3); float dt=Field<float>(c,"t");
        Call(c,"Update"); var after=c.filter.mesh.vertices;
        var expectedV=new Vector3(.99f,1.98f,-2.97f)+dt*new Vector3(0,-9.8f,0);
        Near(after[210],before[210]+dt*expectedV,1e-5f,"PBD free fall"); Near(v[210],expectedV,2e-4f,"PBD velocity");
        Near(after[0],before[0],0,"PBD anchor0"); Near(after[20],before[20],0,"PBD anchor20");
    }
    static void Sphere() {
        foreach(Type type in new[]{typeof(implicit_model),typeof(PBD_model)}) {
            var c=Create(type); GameObject.SetObject("Sphere",Vector3.zero);
            var x=Enumerable.Repeat(new Vector3(10,2,0),25).ToArray();
            x[0]=Vector3.zero; x[20]=new Vector3(1,0,0); x[1]=Vector3.zero; x[2]=new Vector3(1,0,0);
            var before=(Vector3[])x.Clone(); c.filter.mesh.vertices=x;
            var velocity=Enumerable.Repeat(new Vector3(1,2,3),25).ToArray(); Set(c,"V",velocity); float dt=Field<float>(c,"t");
            Call(c,"Collision_Handling"); var after=c.filter.mesh.vertices;
            Near(after[0],before[0],0,"collision anchor0"); Near(after[20],before[20],0,"collision anchor20");
            Near(after[1],new Vector3(0,2.7f,0),1e-6f,"finite center normal");
            Near(after[2],new Vector3(2.7f,0,0),1e-6f,"sphere projection");
            Near(velocity[2],new Vector3(1+1.7f/dt,2,3),1e-4f,"impulse and tangent");
            Near(after[3],before[3],0,"outside point");
        }
    }
    static void CollapsedEdges() {
        var implicitC=(implicit_model)Create(typeof(implicit_model)); var x=new Vector3[3];
        Set(implicitC,"E",new[]{1,2}); Set(implicitC,"L",new[]{.5f}); var g=new Vector3[3];
        Call(implicitC,"Get_Gradient",x,x,Field<float>(implicitC,"t"),g);
        Assert(g.All(a=>float.IsFinite(a.magnitude)),"collapsed spring nonfinite");
        Near(g[1].x+g[2].x,0,0,"collapsed spring balance"); Assert(MathF.Abs(g[1].x)>0,"collapsed spring has no recovery direction");
        var pbd=(PBD_model)Create(typeof(PBD_model)); pbd.filter.mesh.vertices=x;
        Set(pbd,"E",new[]{1,2}); Set(pbd,"L",new[]{.5f}); Set(pbd,"V",new Vector3[3]); Call(pbd,"Strain_Limiting");
        var result=pbd.filter.mesh.vertices; Assert(result.All(a=>float.IsFinite(a.magnitude)),"collapsed PBD nonfinite");
        Assert((result[1]-result[2]).magnitude>0,"collapsed PBD did not separate");
    }
    static void Simulate(Type type,bool moving) {
        var c=Create(type); var mesh=c.filter.mesh; var initial=mesh.vertices; var edges=Field<int[]>(c,"E"); var lengths=Field<float[]>(c,"L");
        float dt=Field<float>(c,"t"),maximumStrain=0,maximumSpeed=0,minimumDistance=float.PositiveInfinity,maximumPinError=0;
        int contactFrames=0; string name=type.Name+(moving?"-moving-sphere":"-original-sphere");
        using(var csv=new StreamWriter(Path.Combine(Output,name+".csv"))) {
            csv.WriteLine("step,time,sphere_x,sphere_y,sphere_z,min_y,max_edge_relative_error,max_speed,min_sphere_distance,max_pin_error");
            for(int step=1;step<=360;step++) {
                // Explicit synthetic drag input; the original scene's sphere is retained in the other case.
                Vector3 center=moving?new Vector3(1.5f*MathF.Sin(step*.02f),-2+.5f*MathF.Sin(step*.01f),0):OriginalSphere;
                GameObject.SetObject("Sphere",center); Call(c,"Update"); var x=mesh.vertices; var v=Field<Vector3[]>(c,"V");
                Assert(x.Length==441&&x.All(p=>float.IsFinite(p.magnitude)),"nonfinite original-grid mesh");
                Assert(v.All(p=>float.IsFinite(p.magnitude)),"nonfinite original-grid velocities");
                float pinError=MathF.Max((x[0]-initial[0]).magnitude,(x[20]-initial[20]).magnitude);
                Near(pinError,0,0,"original anchors changed"); maximumPinError=MathF.Max(maximumPinError,pinError);
                float strain=0; for(int e=0;e<lengths.Length;e++) strain=MathF.Max(strain,MathF.Abs((x[edges[2*e]]-x[edges[2*e+1]]).magnitude/lengths[e]-1));
                float sphereDistance=float.PositiveInfinity;
                for(int i=0;i<x.Length;i++) if(i!=0&&i!=20) sphereDistance=MathF.Min(sphereDistance,(x[i]-center).magnitude);
                Assert(sphereDistance>=2.7f-2e-5f,"sphere projection left a free vertex inside");
                if(sphereDistance<=2.7001f) contactFrames++;
                float speed=v.Max(p=>p.magnitude); maximumSpeed=MathF.Max(maximumSpeed,speed); maximumStrain=MathF.Max(maximumStrain,strain);
                minimumDistance=MathF.Min(minimumDistance,sphereDistance);
                csv.WriteLine(FormattableString.Invariant($"{step},{step*dt:R},{center.x:R},{center.y:R},{center.z:R},{x.Min(p=>p.y):R},{strain:R},{speed:R},{sphereDistance:R},{pinError:R}"));
            }
        }
        // A loose divergence guard is not a physical strain acceptance threshold; actual errors are reported.
        Assert(maximumStrain<10&&maximumSpeed<1000,"numerical trajectory diverged");
        if(moving) Assert(contactFrames>0,"moving-sphere test never produced contact");
        var final=mesh.vertices;
        File.WriteAllText(Path.Combine(Output,name+"-final-mesh.json"),JsonSerializer.Serialize(new{
            vertices=final.Select(p=>new[]{p.x,p.y,p.z}).ToArray(),triangles=mesh.triangles
        }));
        Simulations[name]=new{frames=360,vertices=441,triangles=800,edges=lengths.Length,iterations_per_frame=32,timestep=dt,
            maximum_edge_relative_error=maximumStrain,maximum_speed=maximumSpeed,minimum_free_vertex_sphere_distance=minimumDistance,
            maximum_pin_error=maximumPinError,contact_frames=contactFrames,original_scene_sphere=!moving,
            sphere_path=moving?"Synthetic deterministic sinusoidal center, no Unity mouse/input validation":"Original cloth.unity sphere center (4.5,-5.4133186,13.875066)"};
    }
}
