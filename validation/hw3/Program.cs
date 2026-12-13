using System.Globalization;
using System.Reflection;
using System.Text.Json;
using UnityEngine;

class Program
{
    const BindingFlags Private=BindingFlags.Instance|BindingFlags.NonPublic;
    static readonly List<object> Outcomes=new List<object>();
    static readonly Dictionary<string,object> Diagnostics=new Dictionary<string,object>();
    static readonly Dictionary<string,object> Simulations=new Dictionary<string,object>();
    static int Failures;
    static string Output;
    static void Main(string[] args)
    {
        CultureInfo.CurrentCulture=CultureInfo.InvariantCulture;
        Output=Path.GetFullPath(args[0]); Directory.CreateDirectory(Output);
        Directory.SetCurrentDirectory(Path.GetFullPath(args[1]));
        Check("adapter_unity_max_nan_argument_order_and_signed_zero",AdapterMax);
        Check("edge_column_convention_inverse_and_signed_reference_volume",EdgeMatrices);
        Check("original_400_nodes_1389_tetrahedra_reference_and_render_mapping",OriginalReference);
        Check("direct_and_signed_stretch_stress_vs_independent_energy_derivatives",StressOracle);
        Check("tetrahedral_forces_vs_double_energy_gradient_balance_and_torque",ForceOracle);
        Check("tetrahedral_laplacian_incidence_weighting_simultaneous_update_and_isolated_node",Smoothing);
        Check("gravity_mass_damping_symplectic_step_and_original_ten_substep_jump",Integration);
        Check("floor_restitution_coulomb_tangent_sticking_and_departing_contact",Floor);
        Check("full_house_affine_force_equivalence_direct_and_original_svd_bonus",FullHouseEquivalence);
        foreach(bool principal in new[]{false,true})
        foreach(bool jump in new[]{false,true})
            Check((principal?"principal":"direct")+(jump?"_full_house_jump_360_frames":"_full_house_drop_360_frames"),
                ()=>Simulate(principal,jump));
        File.WriteAllText(Path.Combine(Output,"numerical-summary.json"),JsonSerializer.Serialize(new{
            source_sha=Environment.GetEnvironmentVariable("GITHUB_SHA"),passed=Outcomes.Count-Failures,failed=Failures,
            outcomes=Outcomes,diagnostics=Diagnostics,simulations=Simulations,
            execution_backend=".NET8 compiles exact FVM.cs and the unmodified original package SVD.cs, with an explicitly separate Unity adapter.",
            unity_engine_executed=false,unity_editor_import_verified=false,formal_submission=false,
            limitation="No Unity rendering, import, normals/bounds validation or real event dispatch; Space is an explicit test input. StVK and smoothing do not guarantee inversion prevention or momentum conservation of the damped trajectory."
        },new JsonSerializerOptions{WriteIndented=true})+"\n");
        if(Failures>0) Environment.Exit(1);
    }
    static void Check(string name,Action action) {
        try { action(); Outcomes.Add(new{name,passed=true}); Console.WriteLine("PASS "+name); }
        catch(Exception error) { Failures++; Outcomes.Add(new{name,passed=false,error=error.ToString()}); Console.WriteLine("FAIL "+name+" "+error); }
    }
    static void Assert(bool condition,string message) { if(!condition) throw new Exception(message); }
    static void Near(double actual,double expected,double tolerance,string message) =>
        Assert(double.IsFinite(actual)&&Math.Abs(actual-expected)<=tolerance,$"{message}: {actual} != {expected}");
    static void Near(Vector3 a,Vector3 b,float tolerance,string message) {
        Near(a.x,b.x,tolerance,message+" x"); Near(a.y,b.y,tolerance,message+" y"); Near(a.z,b.z,tolerance,message+" z");
    }
    static T Field<T>(object target,string name)=>(T)target.GetType().GetField(name,Private).GetValue(target);
    static void Set(object target,string name,object value)=>target.GetType().GetField(name,Private).SetValue(target,value);
    static object Call(object target,string name,params object[] args) {
        try { return target.GetType().GetMethod(name,Private).Invoke(target,args); }
        catch(TargetInvocationException error) { throw error.InnerException??error; }
    }
    static FVM Create() { Input.SetFrame(); var c=new FVM(); Call(c,"Start"); return c; }
    static void AdapterMax() {
        Near(Mathf.Max(float.NaN,1e-6f),1e-6f,0,"Unity Max NaN first selects second");
        Assert(float.IsNaN(Mathf.Max(1e-6f,float.NaN)),"Unity Max NaN second selects second");
        Near(Mathf.Max(-2,-3),-2,0,"ordinary Max");
        float negativeZero=BitConverter.Int32BitsToSingle(unchecked((int)0x80000000));
        Assert(BitConverter.SingleToInt32Bits(Mathf.Max(0,negativeZero))==unchecked((int)0x80000000),"equal values select second signed zero");
    }
    static FVM Fixture(Vector3[] positions,int[] tets) {
        var c=new FVM(); int count=positions.Length,nt=tets.Length/4;
        Set(c,"X",(Vector3[])positions.Clone()); Set(c,"number",count); Set(c,"Tet",tets); Set(c,"tet_number",nt);
        Set(c,"V",new Vector3[count]); Set(c,"Force",new Vector3[count]); Set(c,"V_sum",new Vector3[count]); Set(c,"V_num",new int[count]);
        var inverse=new Matrix4x4[nt]; var volumes=new float[nt];
        for(int t=0;t<nt;t++) {
            var dm=(Matrix4x4)Call(c,"Build_Edge_Matrix",t); inverse[t]=dm.inverse;
            volumes[t]=(float)(Math.Abs(Det(Edge(positions,tets,t)))/6);
        }
        Set(c,"inv_Dm",inverse); Set(c,"rest_volume",volumes); return c;
    }
    static readonly Vector3[] SmallRest={new Vector3(.1f,.2f,.1f),new Vector3(1.2f,.1f,0),new Vector3(.1f,1.1f,.2f),new Vector3(.2f,.1f,.9f),new Vector3(-.5f,.5f,1)};
    static readonly int[] SmallTets={0,1,2,3,0,2,1,4};
    static double[,] Edge(Vector3[] x,int[] tets,int t) {
        var result=new double[3,3]; Vector3 origin=x[tets[t*4]];
        for(int row=0;row<3;row++) for(int column=0;column<3;column++) result[row,column]=(double)x[tets[t*4+column+1]][row]-origin[row];
        return result;
    }
    static double Det(double[,] a)=>a[0,0]*(a[1,1]*a[2,2]-a[1,2]*a[2,1])-a[0,1]*(a[1,0]*a[2,2]-a[1,2]*a[2,0])+a[0,2]*(a[1,0]*a[2,1]-a[1,1]*a[2,0]);
    static double[,] Multiply(double[,] a,double[,] b) {
        var result=new double[3,3];
        for(int i=0;i<3;i++) for(int j=0;j<3;j++) for(int k=0;k<3;k++) result[i,j]+=a[i,k]*b[k,j];
        return result;
    }
    // Independent double Gaussian elimination, not Unity/adapter's matrix inverse.
    static double[,] Inverse(double[,] a) {
        var augmented=new double[3,6]; for(int i=0;i<3;i++) { for(int j=0;j<3;j++) augmented[i,j]=a[i,j]; augmented[i,i+3]=1; }
        for(int pivot=0;pivot<3;pivot++) {
            int largest=pivot; for(int r=pivot+1;r<3;r++) if(Math.Abs(augmented[r,pivot])>Math.Abs(augmented[largest,pivot])) largest=r;
            for(int col=0;col<6;col++) (augmented[pivot,col],augmented[largest,col])=(augmented[largest,col],augmented[pivot,col]);
            double scale=augmented[pivot,pivot]; Assert(Math.Abs(scale)>1e-12,"oracle singular reference");
            for(int col=0;col<6;col++) augmented[pivot,col]/=scale;
            for(int row=0;row<3;row++) if(row!=pivot) {
                double factor=augmented[row,pivot]; for(int col=0;col<6;col++) augmented[row,col]-=factor*augmented[pivot,col];
            }
        }
        var inverse=new double[3,3]; for(int i=0;i<3;i++) for(int j=0;j<3;j++) inverse[i,j]=augmented[i,j+3]; return inverse;
    }
    static double[,] Double(Matrix4x4 matrix) {
        var result=new double[3,3]; for(int i=0;i<3;i++) for(int j=0;j<3;j++) result[i,j]=matrix[i,j]; return result;
    }
    static Matrix4x4 Single(double[,] matrix) {
        var result=Matrix4x4.identity; for(int i=0;i<3;i++) for(int j=0;j<3;j++) result[i,j]=(float)matrix[i,j]; return result;
    }
    // Scalar Green-strain energy only. Finite differences provide both stress and force oracles.
    static double Density(double[,] f,double lambda=20000,double mu=5000) {
        double squared=0,trace=0;
        for(int i=0;i<3;i++) for(int j=0;j<3;j++) {
            double c=0; for(int k=0;k<3;k++) c+=f[k,i]*f[k,j];
            double strain=.5*(c-(i==j?1:0)); squared+=strain*strain; if(i==j) trace+=strain;
        }
        return mu*squared+.5*lambda*trace*trace;
    }
    static double Energy(Vector3[] x,Vector3[] reference,int[] tets) {
        double result=0;
        for(int t=0;t<tets.Length/4;t++) {
            double[,] dm=Edge(reference,tets,t),f=Multiply(Edge(x,tets,t),Inverse(dm));
            result+=Math.Abs(Det(dm))/6*Density(f);
        }
        return result;
    }
    static void EdgeMatrices() {
        var c=Fixture(SmallRest,SmallTets); var inverses=Field<Matrix4x4[]>(c,"inv_Dm"); var volumes=Field<float[]>(c,"rest_volume");
        for(int t=0;t<2;t++) {
            var actual=(Matrix4x4)Call(c,"Build_Edge_Matrix",t); var expected=Edge(SmallRest,SmallTets,t);
            var oracleInverse=Inverse(expected);
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) {
                Near(actual[i,j],expected[i,j],2e-7,"edge columns"); Near(inverses[t][i,j],oracleInverse[i,j],5e-6,"reference inverse");
            }
            Near(volumes[t],Math.Abs(Det(expected))/6,2e-7,"positive volume for either orientation");
        }
        Assert(Det(Edge(SmallRest,SmallTets,0))*Det(Edge(SmallRest,SmallTets,1))<0,"fixture did not include opposite orientations");
    }
    static void OriginalReference() {
        var c=Create(); var x=Field<Vector3[]>(c,"X"); var tet=Field<int[]>(c,"Tet");
        Assert(x.Length==400&&tet.Length==1389*4&&c.filter.mesh.vertices.Length==1389*12,"original model dimensions changed");
        var inv=Field<Matrix4x4[]>(c,"inv_Dm"); var volumes=Field<float[]>(c,"rest_volume"); double largestResidual=0;
        for(int t=0;t<1389;t++) {
            var identity=(Matrix4x4)Call(c,"Build_Edge_Matrix",t)*inv[t];
            Assert(volumes[t]>0&&float.IsFinite(volumes[t]),"invalid rest volume");
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) largestResidual=Math.Max(largestResidual,Math.Abs(identity[i,j]-(i==j?1:0)));
        }
        Assert(largestResidual<1e-4,"bad original reference inverse");
        Call(c,"Accumulate_Elastic_Forces"); float largestForce=Field<Vector3[]>(c,"Force").Max(v=>v.magnitude);
        Assert(largestForce<.1,"reference shape has large elastic force");
        var mesh=c.filter.mesh.vertices; Near(mesh[0],x[tet[0]],0,"render mapping first0"); Near(mesh[1],x[tet[2]],0,"render mapping first2");
        Diagnostics["original_reference"]=new{nodes=400,tetrahedra=1389,render_vertices=mesh.Length,maximum_inverse_residual=largestResidual,
            maximum_rest_elastic_force=largestForce,total_reference_volume=volumes.Sum(v=>(double)v)};
    }
    static void StressOracle() {
        var cases=new List<Matrix4x4>{Matrix4x4.identity,Matrix4x4.zero,
            Single(new double[,]{{-.7,.1,0},{0,1.2,.2},{0,0,1.1}}),Single(new double[,]{{0,0,0},{0,1.2,0},{0,0,.8}}),
            Single(new double[,]{{1,0,0},{0,0,0},{0,0,0}}),Single(new double[,]{{1,.7,0},{0,1,.3},{0,0,1}})};
        var random=new Random(1033);
        for(int n=0;n<48;n++) {
            var f=Matrix4x4.identity; for(int i=0;i<3;i++) for(int j=0;j<3;j++) f[i,j]+=(float)(random.NextDouble()-.5)*.7f; cases.Add(f);
        }
        var c=new FVM(); double largestDirect=0,largestPrincipal=0,largestPrincipalRelative=0;
        foreach(var f in cases) {
            var coordinates=Double(f); c.usePrincipalStretchStress=false; var direct=(Matrix4x4)Call(c,"First_PK_Stress",f);
            c.usePrincipalStretchStress=true; var principal=(Matrix4x4)Call(c,"First_PK_Stress",f);
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) {
                double saved=coordinates[i,j],epsilon=1e-5;
                coordinates[i,j]=saved+epsilon; double high=Density(coordinates);
                coordinates[i,j]=saved-epsilon; double low=Density(coordinates); coordinates[i,j]=saved;
                double oracle=(high-low)/(2*epsilon),directError=Math.Abs(direct[i,j]-oracle),principalError=Math.Abs(principal[i,j]-oracle);
                largestDirect=Math.Max(largestDirect,directError); largestPrincipal=Math.Max(largestPrincipal,principalError);
                largestPrincipalRelative=Math.Max(largestPrincipalRelative,principalError/Math.Max(1,Math.Abs(oracle)));
                Near(direct[i,j],oracle,.05+.0001*Math.Abs(oracle),"direct stress energy derivative");
                Near(principal[i,j],oracle,.3+.003*Math.Abs(oracle),"principal stress energy derivative");
            }
        }
        Diagnostics["stress_derivatives"]=new{matrices=cases.Count,components=cases.Count*9,maximum_direct_absolute_error=largestDirect,
            maximum_principal_absolute_error=largestPrincipal,maximum_principal_relative_error=largestPrincipalRelative,
            cases="Identity, zero, inverted, rank2, rank1, shear and 48 deterministic random deformations; original approximate SVD unchanged."};
    }
    static Vector3[] Deform(Vector3[] rest) => rest.Select(p=>new Vector3(1.12f*p.x+.16f*p.y,.91f*p.y+.11f*p.z,.08f*p.x+1.04f*p.z)+new Vector3(.3f,1.2f,-.4f)).ToArray();
    static void ForceOracle() {
        var c=Fixture(SmallRest,SmallTets); var x=Deform(SmallRest); Set(c,"X",x); double largestError=0;
        foreach(bool principal in new[]{false,true}) {
            c.usePrincipalStretchStress=principal; Set(c,"Force",new Vector3[x.Length]); Call(c,"Accumulate_Elastic_Forces"); var force=Field<Vector3[]>(c,"Force");
            Vector3 balance=Vector3.zero,torque=Vector3.zero;
            for(int i=0;i<x.Length;i++) { balance+=force[i]; torque+=Vector3.Cross(x[i],force[i]); }
            Near(balance,Vector3.zero,.01f,"elastic force balance"); Near(torque,Vector3.zero,.03f,"elastic angular balance");
            for(int i=0;i<x.Length;i++) for(int axis=0;axis<3;axis++) {
                Vector3 saved=x[i]; x[i][axis]=saved[axis]+.0002f; double high=Energy(x,SmallRest,SmallTets),upper=x[i][axis];
                x[i][axis]=saved[axis]-.0002f; double low=Energy(x,SmallRest,SmallTets),lower=x[i][axis]; x[i]=saved;
                double oracle=-(high-low)/(upper-lower),error=Math.Abs(force[i][axis]-oracle); largestError=Math.Max(largestError,error);
                Near(force[i][axis],oracle,(principal?.8:.1)+.003*Math.Abs(oracle),"tetra force energy derivative");
            }
        }
        Diagnostics["force_derivatives"]=new{vertices=5,tetrahedra=2,orientations="both signs",maximum_absolute_error=largestError};
    }
    static void Smoothing() {
        var c=Fixture(new Vector3[6],Array.Empty<int>()); Set(c,"Tet",new[]{0,1,2,3,0,2,3,4}); Set(c,"tet_number",2);
        Set(c,"V",new[]{new Vector3(1,0,0),new Vector3(2,0,0),new Vector3(4,0,0),new Vector3(8,0,0),new Vector3(16,0,0),new Vector3(32,0,0)});
        Call(c,"Smooth_Velocities"); var v=Field<Vector3[]>(c,"V");
        float[] expected={4,1+13f/6,5,4+14f/6,8+13f/6,32};
        for(int i=0;i<expected.Length;i++) Near(v[i].x,expected[i],2e-6,"incidence-weighted simultaneous smoothing");
        Set(c,"V",Enumerable.Repeat(new Vector3(2,-3,4),6).ToArray()); Call(c,"Smooth_Velocities");
        foreach(var velocity in Field<Vector3[]>(c,"V")) Near(velocity,new Vector3(2,-3,4),0,"uniform velocity invariance");
    }
    static void Integration() {
        Input.SetFrame(); var c=Fixture(new[]{Vector3.zero},Array.Empty<int>()); Set(c,"mass",2f);
        Set(c,"V",new[]{new Vector3(1,2,3)}); Call(c,"_Update");
        Vector3 expected=(new Vector3(1,2,3)+.003f*new Vector3(0,-9.8f,0))*.999f;
        Near(Field<Vector3[]>(c,"V")[0],expected,1e-7f,"damped velocity"); Near(Field<Vector3[]>(c,"X")[0],.003f*expected,1e-8f,"symplectic position");
        c=Fixture(new[]{Vector3.zero},Array.Empty<int>()); Input.SetFrame("Space"); Call(c,"Update"); Input.SetFrame();
        float vy=0,y=0; for(int i=0;i<10;i++) { vy=(vy+.2f-.003f*9.8f)*.999f; y+=.003f*vy; }
        Near(Field<Vector3[]>(c,"V")[0].y,vy,1e-6,"original key-down branch in ten substeps");
        Near(Field<Vector3[]>(c,"X")[0].y,y,1e-7,"ten position substeps");
    }
    static void Floor() {
        var c=Fixture(new[]{new Vector3(0,-3.2f,0)},Array.Empty<int>()); var v=Field<Vector3[]>(c,"V"); var x=Field<Vector3[]>(c,"X");
        v[0]=new Vector3(3,-2,4); Call(c,"Floor_Collision",0); Near(x[0].y,-3,0,"floor projection"); Near(v[0],new Vector3(2.1f,1,2.8f),2e-6f,"frictional impulse");
        x[0].y=-3.1f; v[0]=new Vector3(.1f,-2,0); Call(c,"Floor_Collision",0); Near(v[0],new Vector3(0,1,0),1e-7f,"tangent sticking");
        x[0].y=-3.1f; v[0]=new Vector3(0,-2,0); Call(c,"Floor_Collision",0); Near(v[0],new Vector3(0,1,0),0,"zero tangent finite");
        x[0].y=-3.1f; v[0]=new Vector3(1,2,3); Call(c,"Floor_Collision",0); Near(v[0],new Vector3(1,2,3),0,"departing contact unchanged");
    }
    static void FullHouseEquivalence() {
        var c=Create(); var x=Deform(Field<Vector3[]>(c,"X")); Set(c,"X",x);
        Set(c,"Force",new Vector3[x.Length]); Call(c,"Accumulate_Elastic_Forces"); var direct=(Vector3[])Field<Vector3[]>(c,"Force").Clone();
        Set(c,"Force",new Vector3[x.Length]); c.usePrincipalStretchStress=true; Call(c,"Accumulate_Elastic_Forces"); var bonus=Field<Vector3[]>(c,"Force");
        double largest=0,scale=direct.Max(v=>v.magnitude); for(int i=0;i<x.Length;i++) largest=Math.Max(largest,(bonus[i]-direct[i]).magnitude);
        Assert(largest<.1+.003*scale,$"original house stress formulations disagree: {largest}, scale {scale}");
        Diagnostics["full_house_force_equivalence"]=new{nodes=400,tetrahedra=1389,maximum_force_difference=largest,maximum_direct_force=scale};
    }
    static void Simulate(bool principal,bool jump) {
        var c=Create(); c.usePrincipalStretchStress=principal;
        var tets=Field<int[]>(c,"Tet"); var inverse=Field<Matrix4x4[]>(c,"inv_Dm"); var volume=Field<float[]>(c,"rest_volume");
        string name=(principal?"principal":"direct")+(jump?"-jump":"-drop");
        double minimumJ=double.PositiveInfinity,maximumJ=double.NegativeInfinity,maximumEnergy=0,maximumSpeed=0,lowestY=double.PositiveInfinity;
        int maximumInverted=0,contactFrames=0;
        using(var csv=new StreamWriter(Path.Combine(Output,name+".csv"))) {
            csv.WriteLine("step,time,center_x,center_y,center_z,min_y,max_speed,min_J,max_J,inverted_tetrahedra,elastic_energy,kinetic_energy,contact_nodes");
            for(int step=1;step<=360;step++) {
                Input.SetFrame(jump&&step==120?new[]{"Space"}:Array.Empty<string>()); Call(c,"Update");
                var x=Field<Vector3[]>(c,"X"); var velocity=Field<Vector3[]>(c,"V");
                Assert(x.All(v=>float.IsFinite(v.magnitude))&&velocity.All(v=>float.IsFinite(v.magnitude)),"nonfinite full house state");
                double minY=x.Min(v=>v.y),speed=velocity.Max(v=>v.magnitude);
                Assert(minY>=-3-1e-6,"floor projection failed"); Assert(speed<10000&&x.All(v=>v.magnitude<1000),"trajectory diverged");
                Vector3 center=Vector3.zero; foreach(var p in x) center+=p/x.Length;
                double minJ=double.PositiveInfinity,maxJ=double.NegativeInfinity,energy=0,kinetic=0; int inverted=0;
                for(int t=0;t<tets.Length/4;t++) {
                    double[,] f=Multiply(Edge(x,tets,t),Double(inverse[t])); double j=Det(f);
                    minJ=Math.Min(minJ,j); maxJ=Math.Max(maxJ,j); if(j<=0) inverted++;
                    energy+=volume[t]*Density(f);
                }
                foreach(var v in velocity) kinetic+=.5*v.sqrMagnitude;
                int contacts=x.Count(v=>v.y<=-3+1e-6f); if(contacts>0) contactFrames++;
                minimumJ=Math.Min(minimumJ,minJ); maximumJ=Math.Max(maximumJ,maxJ); maximumEnergy=Math.Max(maximumEnergy,energy);
                maximumSpeed=Math.Max(maximumSpeed,speed); lowestY=Math.Min(lowestY,minY); maximumInverted=Math.Max(maximumInverted,inverted);
                csv.WriteLine(FormattableString.Invariant($"{step},{step*.03:R},{center.x:R},{center.y:R},{center.z:R},{minY:R},{speed:R},{minJ:R},{maxJ:R},{inverted},{energy:R},{kinetic:R},{contacts}"));
            }
        }
        Input.SetFrame(); Assert(contactFrames>0,"full house never reached floor");
        File.WriteAllText(Path.Combine(Output,name+"-final-mesh.json"),JsonSerializer.Serialize(new{
            vertices=Field<Vector3[]>(c,"X").Select(v=>new[]{v.x,v.y,v.z}).ToArray(),tetrahedra=tets
        }));
        Simulations[name]=new{frames=360,substeps_per_frame=10,substep_dt=.003,nodes=400,tetrahedra=1389,render_vertices=c.filter.mesh.vertices.Length,
            minimum_y=lowestY,maximum_speed=maximumSpeed,minimum_J=minimumJ,maximum_J=maximumJ,maximum_inverted_tetrahedra=maximumInverted,
            maximum_elastic_energy=maximumEnergy,contact_frames=contactFrames,principal_stretch_bonus=principal,
            space_pressed_at_frame=jump?120:0,note="Original ten _Update calls each observe the one-frame Space key-down and add 0.2 to vy; no real Unity input dispatch."};
    }
}
