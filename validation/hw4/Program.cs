using System.Globalization;
using System.Reflection;
using System.Text.Json;
using System.Text.Json.Serialization;
using UnityEngine;

static class Program
{
    const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;
    static string output;
    static readonly List<object> results = new();
    static int failed;
    sealed class VectorJson : JsonConverter<Vector3>
    {
        public override Vector3 Read(ref Utf8JsonReader reader,Type type,JsonSerializerOptions options) => throw new NotSupportedException();
        public override void Write(Utf8JsonWriter writer,Vector3 vector,JsonSerializerOptions options)
        {
            writer.WriteStartObject();writer.WriteNumber("x",vector.x);writer.WriteNumber("y",vector.y);writer.WriteNumber("z",vector.z);writer.WriteEndObject();
        }
    }
    static readonly JsonSerializerOptions Json = new() { WriteIndented=true, IncludeFields=true, Converters={new VectorJson()} };

    sealed class Fixture
    {
        public wave_motion Wave = new();
        public GameObject[] Bodies;
        public BoxCollider[] Boxes;
        public int N;
        public Fixture(int n=100, bool collisions=true)
        {
            N=n;
            using JsonDocument scene=JsonDocument.Parse(File.ReadAllText(Path.Combine(output,"original-scene.json")));
            Bodies=new GameObject[2]; Boxes=new BoxCollider[2];
            string[] names={"Cube","Block"};
            for(int body=0;body<2;body++)
            {
                JsonElement position=scene.RootElement.GetProperty(names[body]).GetProperty("position");
                GameObject go=GameObject.SetObject(names[body],new Vector3(position[0].GetSingle(),position[1].GetSingle(),position[2].GetSingle()));
                Bodies[body]=go;
                Boxes[body]=new BoxCollider { transform=go.transform,enabled=collisions };
                go.SetComponent(Boxes[body]);
                if(body==0) go.SetComponent(new cube_motion()); else go.SetComponent(new block_motion());
            }
            Set(Wave,"size",n); Call(Wave,"Start");
        }
        public T Field<T>(string name) => Get<T>(Wave,name);
        public void Step(float[,] previous,float[,] current,float[,] next) => Call(Wave,"Shallow_Wave",previous,current,next);
        public void Update(params string[] keys) { Input.SetFrame(keys); Call(Wave,"Update"); }
    }
    static T Get<T>(object target,string name) => (T)target.GetType().GetField(name,Private).GetValue(target);
    static void Set(object target,string name,object value) => target.GetType().GetField(name,Private).SetValue(target,value);
    static object Call(object target,string name,params object[] args)
    {
        try { return target.GetType().GetMethod(name,Private).Invoke(target,args); }
        catch(TargetInvocationException e) { throw e.InnerException ?? e; }
    }
    static void Require(bool condition,string message) { if(!condition) throw new Exception(message); }
    static void Near(double actual,double expected,double tolerance,string message)
    {
        Require(double.IsFinite(actual)&&Math.Abs(actual-expected)<=tolerance,$"{message}: actual={actual:R}, expected={expected:R}, tolerance={tolerance:R}");
    }
    static double Sum(float[,] field) { double sum=0; foreach(float v in field) sum+=v; return sum; }
    static void Check(string name,Func<object> test)
    {
        try { object detail=test(); results.Add(new { name,status="passed",detail }); Console.WriteLine($"PASS {name}: {JsonSerializer.Serialize(detail,Json)}"); }
        catch(Exception e) { failed++; results.Add(new { name,status="failed",error=e.ToString() }); Console.WriteLine($"FAIL {name}: {e}"); }
    }
    static Quaternion Around(int axis,double angle)
    {
        var v=new Vector3(); v[axis]=(float)Math.Sin(angle/2);
        return new Quaternion(v.x,v.y,v.z,(float)Math.Cos(angle/2));
    }
    static object OriginalGrid()
    {
        var f=new Fixture(); Vector3[] vertices=f.Wave.filter.mesh.vertices; int[] triangles=f.Wave.filter.mesh.triangles;
        Require(vertices.Length==10000&&triangles.Length==58806,"original mesh counts");
        for(int i=0;i<100;i++) for(int j=0;j<100;j++)
        {
            Vector3 p=vertices[i*100+j]; Near(p.x,-5+.1*i,1e-6,"grid x"); Near(p.z,-5+.1*j,1e-6,"grid z"); Near(p.y,0,0,"flat height");
        }
        for(int k=0;k<triangles.Length;k++) Require(triangles[k]>=0&&triangles[k]<10000,"triangle index");
        foreach(string name in new[]{"old_h","low_h","vh","b","cg_p","cg_r","cg_Ap"})
            Require(f.Field<float[,]>(name).Length==10000,"original array dimensions");
        return new { vertices=vertices.Length,triangles=triangles.Length/3,grid=100,rate=f.Field<float>("rate"),damping=f.Field<float>("damping"),gamma=f.Field<float>("gamma") };
    }
    static object ConservativeDrops()
    {
        var f=new Fixture(9,false); double worst=0;
        foreach(var (i,j,count) in new[]{(4,4,4),(0,4,3),(0,0,2),(8,8,2)})
        {
            var h=new float[9,9]; Call(f.Wave,"Add_Drop",h,i,j,.12f);
            Near(h[i,j],.12,1e-8,"drop center"); int neighbors=0;
            for(int a=0;a<9;a++) for(int b=0;b<9;b++)
            {
                if(a==i&&b==j) continue;
                double expected=Math.Abs(a-i)+Math.Abs(b-j)==1 ? -.12/count : 0;
                Near(h[a,b],expected,1e-8,"drop redistribution"); if(h[a,b]!=0) neighbors++;
            }
            Require(neighbors==count,"corner/edge valid neighbors"); worst=Math.Max(worst,Math.Abs(Sum(h)));
        }
        Near(worst,0,1e-8,"total displaced volume");
        return new { locations=4,maximum_sum_error=worst };
    }
    static object NeumannEigenmode()
    {
        const int n=17,k=3,l=2;
        var f=new Fixture(n,false); var vertices=f.Wave.filter.mesh.vertices;
        double lambda=2*Math.Cos(Math.PI*k/n)+2*Math.Cos(Math.PI*l/n)-4;
        double a=1,old=0; double damp=f.Field<float>("damping"),rate=f.Field<float>("rate");
        for(int i=0;i<n;i++) for(int j=0;j<n;j++) vertices[i*n+j].y=(float)(Math.Cos(Math.PI*k*(i+.5)/n)*Math.Cos(Math.PI*l*(j+.5)/n));
        f.Wave.filter.mesh.vertices=vertices;
        for(int step=0;step<8;step++) { double next=a+damp*(a-old)+rate*lambda*a; old=a;a=next; }
        f.Update(); double error=0,oldError=0;
        var final=f.Wave.filter.mesh.vertices; var previous=f.Field<float[,]>("old_h");
        for(int i=0;i<n;i++) for(int j=0;j<n;j++)
        {
            double basis=Math.Cos(Math.PI*k*(i+.5)/n)*Math.Cos(Math.PI*l*(j+.5)/n);
            error=Math.Max(error,Math.Abs(final[i*n+j].y-a*basis)); oldError=Math.Max(oldError,Math.Abs(previous[i,j]-old*basis));
        }
        Near(error,0,1e-5,"eight-step Neumann cosine mode including edges"); Near(oldError,0,1e-5,"old height is preceding time step");
        var h=new float[n,n]; var oldh=new float[n,n]; var nextH=new float[n,n];
        for(int i=0;i<n;i++) for(int j=0;j<n;j++) h[i,j]=oldh[i,j]=.75f;
        f.Step(oldh,h,nextH); foreach(float value in h) Near(value,.75,0,"constant field invariant");
        return new { steps=8,cosine_eigenvalue=lambda,maximum_height_error=error,maximum_previous_height_error=oldError,constant_field=true };
    }
    // Assemble an independent graph matrix (not the production Laplacian), and
    // solve it with double-precision Gaussian elimination rather than CG.
    static double[,] GraphMatrix(List<(int i,int j)> cells,int n)
    {
        int count=cells.Count; var matrix=new double[count,count];
        for(int row=0;row<count;row++)
        {
            var (i,j)=cells[row]; matrix[row,row]=(i>0?1:0)+(i<n-1?1:0)+(j>0?1:0)+(j<n-1?1:0);
            for(int column=0;column<count;column++) if(Math.Abs(i-cells[column].i)+Math.Abs(j-cells[column].j)==1) matrix[row,column]=-1;
        }
        return matrix;
    }
    static double[] DenseSolve(double[,] matrix,double[] rhs)
    {
        int n=rhs.Length; matrix=(double[,])matrix.Clone(); rhs=(double[])rhs.Clone();
        for(int pivot=0;pivot<n;pivot++)
        {
            int best=pivot; for(int row=pivot+1;row<n;row++) if(Math.Abs(matrix[row,pivot])>Math.Abs(matrix[best,pivot])) best=row;
            Require(Math.Abs(matrix[best,pivot])>1e-12,"nonsingular masked problem");
            for(int col=pivot;col<n;col++) (matrix[best,col],matrix[pivot,col])=(matrix[pivot,col],matrix[best,col]);
            (rhs[best],rhs[pivot])=(rhs[pivot],rhs[best]);
            for(int row=pivot+1;row<n;row++)
            {
                double ratio=matrix[row,pivot]/matrix[pivot,pivot];
                for(int col=pivot;col<n;col++) matrix[row,col]-=ratio*matrix[pivot,col];
                rhs[row]-=ratio*rhs[pivot];
            }
        }
        var x=new double[n]; for(int row=n-1;row>=0;row--) { double value=rhs[row]; for(int col=row+1;col<n;col++) value-=matrix[row,col]*x[col]; x[row]=value/matrix[row,row]; } return x;
    }
    static object OriginalCgOracle()
    {
        const int n=13; var f=new Fixture(n,false); var cells=new List<(int i,int j)>();
        for(int i=0;i<4;i++) for(int j=0;j<3;j++) cells.Add((i,j));
        for(int i=8;i<11;i++) for(int j=7;j<11;j++) cells.Add((i,j));
        var matrix=GraphMatrix(cells,n); var rhs=new double[cells.Count];
        for(int row=0;row<cells.Count;row++) for(int col=0;col<cells.Count;col++) rhs[row]+=matrix[row,col]*(.2+Math.Sin(.37*col));
        var mask=f.Field<bool[,]>("cg_mask"); var b=new float[n,n]; var x=new float[n,n];
        for(int row=0;row<cells.Count;row++) { var (i,j)=cells[row];mask[i,j]=true;b[i,j]=(float)rhs[row];rhs[row]=b[i,j]; }
        var expected=DenseSolve(matrix,rhs); Call(f.Wave,"Conjugate_Gradient",mask,b,x,0,n-1,0,n-1);
        double error=0,residual=0;
        for(int row=0;row<cells.Count;row++)
        {
            var (i,j)=cells[row];error=Math.Max(error,Math.Abs(x[i,j]-expected[row])); double ax=0;
            for(int col=0;col<cells.Count;col++) ax+=matrix[row,col]*x[cells[col].i,cells[col].j];
            residual=Math.Max(residual,Math.Abs(ax-rhs[row]));
        }
        Near(error,0,3e-6,"CG vs dense double oracle"); Near(residual,0,4e-6,"manufactured system residual");
        return new { unknowns=cells.Count,disconnected_regions=2,pool_boundary_included=true,maximum_dense_solution_error=error,maximum_residual=residual };
    }
    static object RotatedUndersides()
    {
        var f=new Fixture(); f.Boxes[1].enabled=false; var h=new float[100,100];
        double worst=0; int compared=0;
        foreach(int axis in new[]{1,0})
        {
            f.Bodies[0].transform.rotation=Around(axis,Math.PI/4); Call(f.Wave,"Build_Contact_Mask",h);
            var mask=f.Field<bool[,]>("cg_mask"); var low=f.Field<float[,]>("low_h");
            double corner=Math.Sqrt(.5);
            for(int i=44;i<=56;i++) for(int j=44;j<=56;j++)
            {
                double x=(i-50)*.1,z=(j-50)*.1;
                bool inside=axis==1 ? Math.Abs(x)+Math.Abs(z)<corner-1e-4 : Math.Abs(x)<.5-1e-4&&Math.Abs(z)<corner-1e-4;
                bool outside=axis==1 ? Math.Abs(x)+Math.Abs(z)>corner+1e-4 : Math.Abs(x)>.5+1e-4||Math.Abs(z)>corner+1e-4;
                if(inside)
                {
                    Require(mask[i,j],"rotated footprint missing"); double expected=axis==1 ? -.5 : -corner+Math.Abs(z);
                    worst=Math.Max(worst,Math.Abs(low[i,j]-expected)); compared++;
                }
                if(outside) Require(!mask[i,j],"rotated bounding-box false positive");
            }
        }
        Near(worst,0,2e-6,"analytic rotated lower planes");
        var box=f.Boxes[0]; box.transform.rotation=Quaternion.identity; box.transform.localScale=new Vector3(2,3,4);
        Require(box.Raycast(new Ray(new Vector3(.6f,-4,.9f),new Vector3(0,1,0)),out var hit,10),"scaled box hit");
        Near(hit.point.y,-1.5,1e-6,"scaled lower plane"); Near(hit.distance,2.5,1e-6,"world-distance ray parameter");
        Require(!box.Raycast(new Ray(Vector3.zero,new Vector3(0,1,0)),out _,10),"inside-origin ray excluded");
        return new { rotations=2,interior_columns=compared,maximum_lower_height_error=worst,scaled_box=true,engine_physics_executed=false };
    }
    static object ContactsAndClearing()
    {
        var f=new Fixture(); var h=new float[100,100]; Call(f.Wave,"Build_Contact_Mask",h);
        var owners=f.Field<int[,]>("pressure_owner"); var low=f.Field<float[,]>("low_h"); int first=0,second=0;
        for(int i=0;i<100;i++) for(int j=0;j<100;j++)
        {
            double x=i*.1-5,z=j*.1-5;
            bool a=Math.Abs(x)<=.500001&&Math.Abs(z)<=.500001,b=Math.Abs(x+2.12)<=.500001&&Math.Abs(z)<=.500001;
            Require(owners[i,j]==(a?0:b?1:-1),"original two-box contact footprint");
            if(a) first++; if(b) second++; if(a||b) Near(low[i,j],-.5,1e-6,"original bottom");
        }
        f.Bodies[1].transform.position=new Vector3(0,-.2f,0); Call(f.Wave,"Build_Contact_Mask",h);
        Require(owners[50,50]==1,"overlap uses lower box once"); Near(low[50,50],-.7,1e-6,"overlap lower surface");
        foreach(string field in new[]{"vh","cg_p","cg_r","cg_Ap"}) { var a=f.Field<float[,]>(field); for(int i=0;i<100;i++) for(int j=0;j<100;j++) a[i,j]=17; }
        foreach(var body in f.Bodies) body.transform.position=new Vector3(0,2,0);
        Call(f.Wave,"Build_Contact_Mask",h);
        foreach(bool value in f.Field<bool[,]>("cg_mask")) Require(!value,"above-water boxes have no mask");
        foreach(string field in new[]{"vh","cg_p","cg_r","cg_Ap"}) foreach(float v in f.Field<float[,]>(field)) Near(v,0,0,"clear old pressure and search directions");
        return new { cube_columns=first,block_columns=second,overlap=true,above_water=true,stale_search_and_pressure_cleared=true };
    }
    static object CouplingIdentity()
    {
        var f=new Fixture(); var h=new float[100,100];var previous=new float[100,100];var next=new float[100,100]; f.Step(previous,h,next);
        var mask=f.Field<bool[,]>("cg_mask");var low=f.Field<float[,]>("low_h");var pressure=f.Field<float[,]>("vh");
        double error=0,maximum=0; int count=0;
        for(int i=0;i<100;i++) for(int j=0;j<100;j++)
        {
            if(mask[i,j]) { error=Math.Max(error,Math.Abs(h[i,j]-f.Field<float>("gamma")*low[i,j]));count++; }
            else Near(pressure[i,j],0,0,"zero pressure outside mask");
            maximum=Math.Max(maximum,pressure[i,j]); Near(previous[i,j],0,0,"old heights before coupling");
        }
        // Float CG stops on its recursively updated residual. Recompute the true
        // residual independently, and carry it into the correction error bound.
        // The absolute 1e-7 ceiling remains a separate quality check.
        double maximumResidual=0;
        for(int i=0;i<100;i++) for(int j=0;j<100;j++) if(mask[i,j])
        {
            double ax=0; foreach(var (di,dj) in new[]{(-1,0),(1,0),(0,-1),(0,1)})
                if(i+di>=0&&i+di<100&&j+dj>=0&&j+dj<100) ax+=((double)pressure[i,j]-pressure[i+di,j+dj])/f.Field<float>("gamma");
            maximumResidual=Math.Max(maximumResidual,Math.Abs(ax-f.Field<float[,]>("b")[i,j]));
        }
        double bound=f.Field<float>("rate")*f.Field<float>("gamma")*maximumResidual+2e-9;
        Near(error,0,bound,"correction bounded by independently recomputed CG residual and float rounding");
        Near(error,0,1e-7,"absolute masked correction error ceiling"); Near(Sum(h),0,1e-7,"pressure Laplacian conserves water"); Require(maximum>0,"nonzero solved pressure");
        return new { contact_columns=count,maximum_correction_error=error,maximum_true_cg_residual=maximumResidual,residual_based_error_bound=bound,total_height=Sum(h),maximum_virtual_height=maximum };
    }
    static object WrenchAndRigidStep()
    {
        var f=new Fixture(); var owners=f.Field<int[,]>("pressure_owner");
        for(int i=0;i<100;i++) for(int j=0;j<100;j++) owners[i,j]=-1;
        owners[50,50]=0; owners[51,50]=0;
        f.Field<float[,]>("vh")[50,50]=200; f.Field<float[,]>("vh")[51,50]=100;
        Set(f.Wave,"solve_li",50);Set(f.Wave,"solve_ui",51);Set(f.Wave,"solve_lj",50);Set(f.Wave,"solve_uj",50);
        object[] args={0,Vector3.zero,Vector3.zero}; Call(f.Wave,"Pressure_Wrench",args);
        var force=(Vector3)args[1];var torque=(Vector3)args[2];
        Near(force.y,3,1e-6,"cell area pressure force"); Near(torque.z,.1,1e-6,"lever arm cross force"); Near(torque.x,0,0,"balanced z lever");
        f.Bodies[0].transform.localScale=new Vector3(2,1,3); f.Bodies[0].transform.rotation=Around(1,Math.PI/2);
        f.Bodies[1].GetComponent<block_motion>().block_move=true;
        Vector3 before=f.Bodies[1].transform.position; Set(f.Wave,"block_v",new Vector3(1,2,3));Set(f.Wave,"block_w",new Vector3(1,2,3));
        Call(f.Wave,"Update_Bodies"); var v=f.Field<Vector3>("cube_v");var w=f.Field<Vector3>("cube_w");
        double dt=f.Field<float>("body_dt"),mass=f.Wave.cubeMass;
        Near(v.y,dt*(3/mass-9.8)*.999,1e-7,"gravity and pressure velocity");
        Near(w.z,dt*torque.z/(mass*10/12)*.99,2e-8,"rotated nonuniform cuboid inertia");
        Near(f.Bodies[0].transform.position.y,dt*v.y,1e-8,"semiimplicit position");
        Near((f.Bodies[1].transform.position-before).magnitude,0,0,"dragged body retains pose");
        Near(f.Field<Vector3>("block_v").magnitude,0,0,"drag resets velocity"); Near(f.Field<Vector3>("block_w").magnitude,0,0,"drag resets angular velocity");
        Quaternion q=f.Bodies[0].transform.rotation;double norm=Math.Sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);Near(norm,1,1e-7,"unit orientation");
        return new { force_y=force.y,torque_z=torque.z,velocity_y=v.y,angular_z=w.z,quaternion_norm=norm,drag_respected=true };
    }
    static object ActualRKeyPath()
    {
        var f=new Fixture(19,false);
        // Deliberately use the adapter's documented System.Random stream. This
        // verifies the real r branch, not UnityEngine.Random sequence identity.
        var rng=new System.Random(713);int i=rng.Next(0,19),j=rng.Next(0,19);float amount=.05f+.1f*(float)rng.NextDouble();
        var h=new float[19,19];h[i,j]=amount; int count=(i>0?1:0)+(i<18?1:0)+(j>0?1:0)+(j<18?1:0);
        foreach(var (di,dj) in new[]{(-1,0),(1,0),(0,-1),(0,1)}) if(i+di>=0&&i+di<19&&j+dj>=0&&j+dj<19) h[i+di,j+dj]=-amount/count;
        // Independent scalar recurrence oracle for eight steps, including all edges.
        var old=new double[19,19]; var current=new double[19,19];for(int a=0;a<19;a++) for(int b=0;b<19;b++) current[a,b]=h[a,b];
        for(int step=0;step<8;step++)
        {
            var next=new double[19,19];for(int a=0;a<19;a++) for(int b=0;b<19;b++)
            {
                double lap=0; foreach(var (di,dj) in new[]{(-1,0),(1,0),(0,-1),(0,1)}) if(a+di>=0&&a+di<19&&b+dj>=0&&b+dj<19) lap+=current[a+di,b+dj]-current[a,b];
                next[a,b]=current[a,b]+f.Field<float>("damping")*(current[a,b]-old[a,b])+f.Field<float>("rate")*lap;
            }
            old=current;current=next;
        }
        UnityEngine.Random.InitState(713); f.Update("r"); double error=0;var final=f.Wave.filter.mesh.vertices;
        for(int a=0;a<19;a++) for(int b=0;b<19;b++) error=Math.Max(error,Math.Abs(final[a*19+b].y-current[a,b]));
        Near(error,0,2e-7,"r branch, scalar eight-step oracle and mesh writeback");
        return new { row=i,column=j,amplitude=amount,maximum_height_error=error,unity_rng_identity_claimed=false };
    }
    static object VolumeRoundoffMode()
    {
        var f=new Fixture(19,false); var h=new float[19,19];var old=new float[19,19];var next=new float[19,19];
        for(int i=0;i<19;i++) for(int j=0;j<19;j++) { h[i,j]=.25f+(float)Math.Sin(i*1.7+j)*.02f;old[i,j]=h[i,j]-.001f; }
        double before=Sum(h),previous=Sum(old),maximumModeError=0;
        for(int step=0;step<256;step++)
        {
            double expected=before+f.Field<float>("damping")*(before-previous);f.Step(old,h,next);
            double actual=Sum(h);maximumModeError=Math.Max(maximumModeError,Math.Abs(actual-expected));previous=before;before=actual;
        }
        Near(maximumModeError,0,1e-7,"nonzero mean velocity follows damped zero-mode recurrence");Require(before>100,"nonzero mode was not reset to zero");
        double correction=f.Field<double>("maximum_volume_roundoff_correction");Near(correction,0,1e-5,"roundoff-only point correction");
        return new { substeps=256,nonzero_mean_velocity=true,maximum_zero_mode_error=maximumModeError,maximum_point_roundoff_correction=correction };
    }
    static double Residual(Fixture f)
    {
        int n=f.N;var mask=f.Field<bool[,]>("cg_mask");var b=f.Field<float[,]>("b");var p=f.Field<float[,]>("vh");double sum=0,rhs=0,gamma=f.Field<float>("gamma");
        for(int i=0;i<n;i++) for(int j=0;j<n;j++) if(mask[i,j])
        {
            double ax=0;
            foreach(var (di,dj) in new[]{(-1,0),(1,0),(0,-1),(0,1)})
                if(i+di>=0&&i+di<n&&j+dj>=0&&j+dj<n) ax+=(p[i,j]-p[i+di,j+dj])/gamma;
            double delta=ax-b[i,j];sum+=delta*delta;rhs+=(double)b[i,j]*b[i,j];
        }
        return Math.Sqrt(sum)/Math.Max(1,Math.Sqrt(rhs));
    }
    static object FullTrajectory(string mode)
    {
        bool free=mode=="free",moving=mode=="moving",twoWay=mode=="two-way";
        var f=new Fixture(100,!free); f.Wave.twoWayCoupling=twoWay;
        var vertices=f.Wave.filter.mesh.vertices; var initial=new float[100,100];
        // Identical localized initial disturbance, original zero old_h, unchanged
        // original block positions. Includes an asymmetric disturbance for torque.
        Call(f.Wave,"Add_Drop",initial,52,53,.12f); Call(f.Wave,"Add_Drop",initial,25,48,.09f);
        for(int i=0;i<100;i++) for(int j=0;j<100;j++) vertices[i*100+j].y=initial[i,j];
        f.Wave.filter.mesh.vertices=vertices;
        double maxHeight=0,minHeight=0,maxVolume=0,maxResidual=0,maxPressure=0,maxAngular=0,maxSpeed=0,maxOrientationError=0;
        int contactFrames0=0,contactFrames1=0,totalFrames=360;
        using var csv=new StreamWriter(Path.Combine(output,$"{mode}-trajectory.csv"));
        csv.WriteLine("frame,substeps,min_height,max_height,sum_height,virtual_height_max,mask_cube,mask_block,relative_cg_residual,cube_x,cube_y,cube_z,block_x,block_y,block_z,cube_speed,block_speed,cube_angular_speed,block_angular_speed,max_quaternion_norm_error");
        for(int frame=0;frame<totalFrames;frame++)
        {
            if(moving)
            {
                double t=frame/60.0;
                f.Bodies[0].transform.position=new Vector3((float)(.65*Math.Sin(t)),0,(float)(.3*Math.Sin(1.3*t)));
                f.Bodies[0].transform.rotation=Around(0,.28*Math.Sin(.7*t))*Around(1,.4*Math.Sin(t));
                f.Bodies[1].transform.position=new Vector3(-2.12f+(float)(.5*Math.Sin(.8*t)),0,(float)(.35*Math.Sin(t)));
                f.Bodies[1].transform.rotation=Around(2,.23*Math.Sin(.9*t));
            }
            if(frame==80||frame==160) { UnityEngine.Random.InitState(1034+frame); f.Update("r"); } else f.Update();
            vertices=f.Wave.filter.mesh.vertices;
            double lo=double.PositiveInfinity,hi=double.NegativeInfinity,sum=0,pressure=0;int c0=0,c1=0;
            var owners=f.Field<int[,]>("pressure_owner");var p=f.Field<float[,]>("vh");
            for(int i=0;i<100;i++) for(int j=0;j<100;j++)
            {
                float y=vertices[i*100+j].y;Require(float.IsFinite(y),$"{mode} nonfinite water at {frame}");lo=Math.Min(lo,y);hi=Math.Max(hi,y);sum+=y;
                Require(float.IsFinite(p[i,j]),"finite pressure");pressure=Math.Max(pressure,p[i,j]);if(owners[i,j]==0)c0++;if(owners[i,j]==1)c1++;
            }
            double residual=Residual(f); var cv=f.Field<Vector3>("cube_v");var bv=f.Field<Vector3>("block_v");var cw=f.Field<Vector3>("cube_w");var bw=f.Field<Vector3>("block_w");
            double qerr=0;foreach(var body in f.Bodies) { Quaternion q=body.transform.rotation;double norm=Math.Sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);Require(double.IsFinite(norm)&&float.IsFinite(body.transform.position.y),"finite rigid pose");qerr=Math.Max(qerr,Math.Abs(norm-1)); }
            maxHeight=Math.Max(maxHeight,hi);minHeight=Math.Min(minHeight,lo);maxVolume=Math.Max(maxVolume,Math.Abs(sum));maxPressure=Math.Max(maxPressure,pressure);maxResidual=Math.Max(maxResidual,residual);
            maxSpeed=Math.Max(maxSpeed,Math.Max(cv.magnitude,bv.magnitude));maxAngular=Math.Max(maxAngular,Math.Max(cw.magnitude,bw.magnitude));maxOrientationError=Math.Max(maxOrientationError,qerr);
            if(c0>0)contactFrames0++;if(c1>0)contactFrames1++;
            Vector3 cp=f.Bodies[0].transform.position,bp=f.Bodies[1].transform.position;
            double[] row={frame+1,(frame+1)*8,lo,hi,sum,pressure,c0,c1,residual,cp.x,cp.y,cp.z,bp.x,bp.y,bp.z,cv.magnitude,bv.magnitude,cw.magnitude,bw.magnitude,qerr};
            csv.WriteLine(string.Join(",",row.Select(v=>v.ToString("R",CultureInfo.InvariantCulture))));
        }
        File.WriteAllText(Path.Combine(output,$"{mode}-final.json"),JsonSerializer.Serialize(new { grid=100,spacing=.1,heights=vertices.Select(v=>v.y).ToArray(),bodies=f.Bodies.Select(body=>new { position=body.transform.position,rotation=body.transform.rotation,scale=body.transform.localScale }).ToArray() },Json));
        double roundoff=f.Field<double>("maximum_volume_roundoff_correction");
        var summary=new { mode,frames=totalFrames,substeps=totalFrames*8,vertices=10000,minimum_height=minHeight,maximum_height=maxHeight,maximum_sum_height_drift=maxVolume,maximum_point_roundoff_correction=roundoff,maximum_virtual_height=maxPressure,maximum_relative_cg_residual=maxResidual,cube_contact_frames=contactFrames0,block_contact_frames=contactFrames1,maximum_body_speed=maxSpeed,maximum_angular_speed=maxAngular,maximum_quaternion_norm_error=maxOrientationError,final_cube_position=f.Bodies[0].transform.position,final_block_position=f.Bodies[1].transform.position };
        File.WriteAllText(Path.Combine(output,$"{mode}-summary.json"),JsonSerializer.Serialize(summary,Json));
        // These are numerical integrity checks, not a claimed course grading rubric.
        Require(maxHeight-minHeight>1e-4,"nontrivial water motion");
        Near(maxVolume,0,.002,"conservation of total column height over 2880 steps");
        Near(roundoff,0,1e-5,"roundoff correction does not replace the wave dynamics");
        Require(maxResidual<2e-4,"masked CG residual");
        if(!free) Require(contactFrames0>0&&contactFrames1>0&&maxPressure>0,"both original blocks coupled");
        if(twoWay) Require(maxSpeed>.01&&maxAngular>1e-5,"two-way translation and torque actually exercised");
        Near(maxOrientationError,0,2e-7,"orientation normalization");
        return summary;
    }
    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture=CultureInfo.InvariantCulture;output=args[0];Directory.CreateDirectory(output);
        Check("original 100x100 grid and parameters",OriginalGrid);
        Check("interior edge corner conservative drops",ConservativeDrops);
        Check("Neumann eigenmode eight updates and previous height",NeumannEigenmode);
        Check("original CG against independent dense solve and boundary islands",OriginalCgOracle);
        Check("analytic rotated underside and scaled ray geometry",RotatedUndersides);
        Check("both original boxes overlap and moved pressure clearing",ContactsAndClearing);
        Check("masked coupling identity and volume conservation",CouplingIdentity);
        Check("pressure force torque world inertia and drag",WrenchAndRigidStep);
        Check("actual r key load writeback against scalar oracle",ActualRKeyPath);
        Check("float roundoff restoration preserves nonzero mean velocity",VolumeRoundoffMode);
        foreach(string mode in new[]{"free","static","moving","two-way"}) Check($"full 100x100 360-frame {mode}",()=>FullTrajectory(mode));
        var summary=new { checks=results.Count,passed=results.Count-failed,failed,unity_engine_executed=false,adapter="System.Numerics plus analytic oriented-box geometry; no renderer, PhysX or mouse/camera execution",results };
        File.WriteAllText(Path.Combine(output,"summary.json"),JsonSerializer.Serialize(summary,Json));
        Console.WriteLine($"{results.Count-failed}/{results.Count} checks passed; Unity engine not executed.");return failed==0?0:1;
    }
}
