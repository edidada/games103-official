using UnityEngine;
using System.Collections;
using System;

public class wave_motion : MonoBehaviour
{
    int size         = 100;
    float rate         = 0.005f;
    float gamma        = 0.004f;
    float damping     = 0.996f;
    float[,]     old_h;
    float[,]    low_h;
    float[,]    vh;
    float[,]    b;

    bool [,]    cg_mask;
    float[,]    cg_p;
    float[,]    cg_r;
    float[,]    cg_Ap;
    bool     tag=true;

    Vector3     cube_v = Vector3.zero;
    Vector3     cube_w = Vector3.zero;
    Vector3 block_v = Vector3.zero;
    Vector3 block_w = Vector3.zero;
    GameObject[] bodies;
    Collider[] body_colliders;
    int[,] pressure_owner;
    int solve_li, solve_ui, solve_lj, solve_uj;
    public bool twoWayCoupling = false;
    public float cubeMass = 0.2f;
    public float blockMass = 0.2f;
    float body_dt = 0.004f;
    float pressure_force_scale = 1;
    double maximum_volume_roundoff_correction;


    // Use this for initialization
    void Start ()
    {
        Mesh mesh = GetComponent<MeshFilter> ().mesh;
        mesh.Clear ();

        Vector3[] X=new Vector3[size*size];

        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
        {
            X[i*size+j].x=i*0.1f-size*0.05f;
            X[i*size+j].y=0;
            X[i*size+j].z=j*0.1f-size*0.05f;
        }

        int[] T = new int[(size - 1) * (size - 1) * 6];
        int index = 0;
        for (int i=0; i<size-1; i++)
        for (int j=0; j<size-1; j++)
        {
            T[index*6+0]=(i+0)*size+(j+0);
            T[index*6+1]=(i+0)*size+(j+1);
            T[index*6+2]=(i+1)*size+(j+1);
            T[index*6+3]=(i+0)*size+(j+0);
            T[index*6+4]=(i+1)*size+(j+1);
            T[index*6+5]=(i+1)*size+(j+0);
            index++;
        }
        mesh.vertices  = X;
        mesh.triangles = T;
        mesh.RecalculateNormals ();

        low_h     = new float[size,size];
        old_h     = new float[size,size];
        vh           = new float[size,size];
        b           = new float[size,size];

        cg_mask    = new bool [size,size];
        cg_p     = new float[size,size];
        cg_r     = new float[size,size];
        cg_Ap     = new float[size,size];

        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
        {
            low_h[i,j]=99999;
            old_h[i,j]=0;
            vh[i,j]=0;
        }
        bodies = new GameObject[] { GameObject.Find("Cube"), GameObject.Find("Block") };
        body_colliders = new Collider[2];
        for (int body=0; body<2; body++)
        {
            if (bodies[body]==null) throw new InvalidOperationException("Original block missing");
            body_colliders[body]=bodies[body].GetComponent<Collider>();
            if (body_colliders[body]==null) throw new InvalidOperationException("Block collider missing");
        }
        pressure_owner = new int[size,size];
    }

    void A_Times(bool[,] mask, float[,] x, float[,] Ax, int li, int ui, int lj, int uj)
    {
        for(int i=li; i<=ui; i++)
        for(int j=lj; j<=uj; j++)
        if(i>=0 && j>=0 && i<size && j<size && mask[i,j])
        {
            Ax[i,j]=0;
            if(i!=0)        Ax[i,j]-=x[i-1,j]-x[i,j];
            if(i!=size-1)    Ax[i,j]-=x[i+1,j]-x[i,j];
            if(j!=0)        Ax[i,j]-=x[i,j-1]-x[i,j];
            if(j!=size-1)    Ax[i,j]-=x[i,j+1]-x[i,j];
        }
    }

    float Dot(bool[,] mask, float[,] x, float[,] y, int li, int ui, int lj, int uj)
    {
        float ret=0;
        for(int i=li; i<=ui; i++)
        for(int j=lj; j<=uj; j++)
        if(i>=0 && j>=0 && i<size && j<size && mask[i,j])
        {
            ret+=x[i,j]*y[i,j];
        }
        return ret;
    }

    void Conjugate_Gradient(bool[,] mask, float[,] b, float[,] x, int li, int ui, int lj, int uj)
    {
        //Solve the Laplacian problem by CG.
        A_Times(mask, x, cg_r, li, ui, lj, uj);

        for(int i=li; i<=ui; i++)
        for(int j=lj; j<=uj; j++)
        if(i>=0 && j>=0 && i<size && j<size && mask[i,j])
        {
            cg_p[i,j]=cg_r[i,j]=b[i,j]-cg_r[i,j];
        }

        float rk_norm=Dot(mask, cg_r, cg_r, li, ui, lj, uj);

        for(int k=0; k<128; k++)
        {
            if(rk_norm<1e-10f)    break;
            A_Times(mask, cg_p, cg_Ap, li, ui, lj, uj);
            float alpha=rk_norm/Dot(mask, cg_p, cg_Ap, li, ui, lj, uj);

            for(int i=li; i<=ui; i++)
            for(int j=lj; j<=uj; j++)
            if(i>=0 && j>=0 && i<size && j<size && mask[i,j])
            {
                x[i,j]   +=alpha*cg_p[i,j];
                cg_r[i,j]-=alpha*cg_Ap[i,j];
            }

            float _rk_norm=Dot(mask, cg_r, cg_r, li, ui, lj, uj);
            float beta=_rk_norm/rk_norm;
            rk_norm=_rk_norm;

            for(int i=li; i<=ui; i++)
            for(int j=lj; j<=uj; j++)
            if(i>=0 && j>=0 && i<size && j<size && mask[i,j])
            {
                cg_p[i,j]=cg_r[i,j]+beta*cg_p[i,j];
            }
        }

    }

    void Shallow_Wave(float[,] old_h, float[,] h, float [,] new_h)
    {
        //Step 1:
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
            new_h[i,j]=(float)((double)h[i,j]+damping*((double)h[i,j]-old_h[i,j])+rate*Laplacian(h,i,j));

        //Step 2: Block->Water coupling
        Build_Contact_Mask(new_h);
        if (solve_li<=solve_ui && solve_lj<=solve_uj)
            Conjugate_Gradient(cg_mask,b,vh,solve_li,solve_ui,solve_lj,solve_uj);
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++) vh[i,j]*=gamma;
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++) new_h[i,j]=(float)((double)new_h[i,j]+rate*Laplacian(vh,i,j));

        //Step 3
        Preserve_Volume(old_h,h,new_h);
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
        {
            old_h[i,j]=h[i,j];
            h[i,j]=new_h[i,j];
        }

        //Step 4: Water->Block coupling.
        if (twoWayCoupling) Update_Bodies();
    }

    void Preserve_Volume(float[,] previous,float[,] current,float[,] next)
    {
        // Both Neumann Laplacians sum to zero. The exact recurrence therefore
        // has this known zero-frequency mode. Restore only float rounding loss;
        // preserve nonzero mean velocity instead of forcing the pool to zero.
        double current_sum=0,previous_sum=0,next_sum=0;
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
        {
            current_sum+=current[i,j]; previous_sum+=previous[i,j]; next_sum+=next[i,j];
        }
        double target=current_sum+damping*(current_sum-previous_sum);
        double correction=(target-next_sum)/(size*size);
        next_sum=0;
        int ri=0,rj=0;
        float smallest=float.PositiveInfinity;
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
        {
            float before=next[i,j];
            next[i,j]=(float)((double)before+correction);
            maximum_volume_roundoff_correction=Math.Max(maximum_volume_roundoff_correction,Math.Abs((double)next[i,j]-before));
            next_sum+=next[i,j];
            if (Math.Abs(next[i,j])<smallest) { smallest=Math.Abs(next[i,j]); ri=i; rj=j; }
        }
        // A second quantization may erase some uniform increments. Put its
        // residual in the column with the finest float resolution.
        float remainder_before=next[ri,rj];
        next[ri,rj]=(float)((double)remainder_before+target-next_sum);
        maximum_volume_roundoff_correction=Math.Max(maximum_volume_roundoff_correction,Math.Abs((double)next[ri,rj]-remainder_before));
    }

    double Laplacian(float[,] field,int i,int j)
    {
        // Missing neighbors equal the boundary column (zero normal derivative).
        // Accumulate differences and the recurrence in double precision to
        // reduce cancellation-driven mean-water drift over many float steps.
        double value=0;
        if (i>0) value+=(double)field[i-1,j]-field[i,j];
        if (i<size-1) value+=(double)field[i+1,j]-field[i,j];
        if (j>0) value+=(double)field[i,j-1]-field[i,j];
        if (j<size-1) value+=(double)field[i,j+1]-field[i,j];
        return value;
    }

    void Add_Drop(float[,] h,int i,int j,float amount)
    {
        int count=(i>0 ? 1 : 0)+(i<size-1 ? 1 : 0)+(j>0 ? 1 : 0)+(j<size-1 ? 1 : 0);
        if (count==0) return;
        h[i,j]+=amount;
        float share=amount/count;
        if (i>0) h[i-1,j]-=share;
        if (i<size-1) h[i+1,j]-=share;
        if (j>0) h[i,j-1]-=share;
        if (j<size-1) h[i,j+1]-=share;
    }

    void Build_Contact_Mask(float[,] predicted)
    {
        // Out-of-mask pressure and CG search directions must be zero, including
        // columns vacated by a moving block and columns between the two blocks.
        Array.Clear(cg_p,0,cg_p.Length);
        Array.Clear(cg_r,0,cg_r.Length);
        Array.Clear(cg_Ap,0,cg_Ap.Length);
        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++)
        {
            cg_mask[i,j]=false; vh[i,j]=0; b[i,j]=0;
            low_h[i,j]=99999; pressure_owner[i,j]=-1;
        }
        solve_li=size; solve_ui=-1; solve_lj=size; solve_uj=-1;
        Physics.SyncTransforms();
        for (int body=0; body<2; body++)
        {
            Collider collider=body_colliders[body];
            if (!collider.enabled) continue;
            Bounds box=collider.bounds;
            int li=Math.Max(0,(int)Math.Ceiling((box.min.x+size*0.05f)/0.1f-1e-5f));
            int ui=Math.Min(size-1,(int)Math.Floor((box.max.x+size*0.05f)/0.1f+1e-5f));
            int lj=Math.Max(0,(int)Math.Ceiling((box.min.z+size*0.05f)/0.1f-1e-5f));
            int uj=Math.Min(size-1,(int)Math.Floor((box.max.z+size*0.05f)/0.1f+1e-5f));
            for (int i=li; i<=ui; i++)
            for (int j=lj; j<=uj; j++)
            {
                float x=i*0.1f-size*0.05f, z=j*0.1f-size*0.05f;
                Ray ray=new Ray(new Vector3(x,box.min.y-0.1f,z),new Vector3(0,1,0));
                RaycastHit hit;
                if (!collider.Raycast(ray,out hit,box.size.y+0.2f)) continue;
                if (hit.point.y>=predicted[i,j] || hit.point.y>=low_h[i,j]) continue;
                low_h[i,j]=hit.point.y;
                cg_mask[i,j]=true; pressure_owner[i,j]=body;
                solve_li=Math.Min(solve_li,i); solve_ui=Math.Max(solve_ui,i);
                solve_lj=Math.Min(solve_lj,j); solve_uj=Math.Max(solve_uj,j);
            }
        }
        // Both blocks form one masked Poisson system; overlap uses the lowest
        // underside once, instead of displacing the same column twice.
        if (solve_li<=solve_ui && solve_lj<=solve_uj)
        for (int i=solve_li; i<=solve_ui; i++)
        for (int j=solve_lj; j<=solve_uj; j++)
            if (cg_mask[i,j]) b[i,j]=(predicted[i,j]-low_h[i,j])/rate;
    }

    void Pressure_Wrench(int body,out Vector3 force,out Vector3 torque)
    {
        force=Vector3.zero; torque=Vector3.zero;
        if (solve_li>solve_ui || solve_lj>solve_uj) return;
        for (int i=solve_li; i<=solve_ui; i++)
        for (int j=solve_lj; j<=solve_uj; j++)
            if (pressure_owner[i,j]==body)
            {
                Vector3 cell_force=new Vector3(0,Mathf.Max(0,vh[i,j])*0.01f*pressure_force_scale,0);
                Vector3 point=new Vector3(i*0.1f-size*0.05f,low_h[i,j],j*0.1f-size*0.05f);
                force+=cell_force;
                torque+=Vector3.Cross(point-bodies[body].transform.position,cell_force);
            }
    }

    void Update_Bodies()
    {
        for (int body=0; body<2; body++)
        {
            Vector3 velocity=body==0 ? cube_v : block_v;
            Vector3 angular=body==0 ? cube_w : block_w;
            bool dragging=body==0 ? bodies[body].GetComponent<cube_motion>().cube_move : bodies[body].GetComponent<block_motion>().block_move;
            if (dragging) { velocity=Vector3.zero; angular=Vector3.zero; }
            else
            {
                float mass=body==0 ? cubeMass : blockMass;
                if (mass<=0) throw new InvalidOperationException("Positive body mass required");
                Vector3 force,torque; Pressure_Wrench(body,out force,out torque);
                Transform pose=bodies[body].transform;
                BoxCollider box=bodies[body].GetComponent<BoxCollider>();
                Vector3 scale=pose.lossyScale;
                Vector3 dimensions=new Vector3(box.size.x*scale.x,box.size.y*scale.y,box.size.z*scale.z);
                Vector3 inertia=new Vector3(mass*(dimensions.y*dimensions.y+dimensions.z*dimensions.z)/12,
                    mass*(dimensions.x*dimensions.x+dimensions.z*dimensions.z)/12,
                    mass*(dimensions.x*dimensions.x+dimensions.y*dimensions.y)/12);
                Matrix4x4 local_I=Matrix4x4.identity,local_inverse=Matrix4x4.identity;
                for (int axis=0; axis<3; axis++) { local_I[axis,axis]=inertia[axis]; local_inverse[axis,axis]=1/inertia[axis]; }
                Matrix4x4 rotation=Matrix4x4.Rotate(pose.rotation);
                Matrix4x4 world_I=rotation*local_I*rotation.transpose;
                Matrix4x4 world_inverse=rotation*local_inverse*rotation.transpose;
                velocity=(velocity+body_dt*(force/mass+new Vector3(0,-9.8f,0)))*0.999f;
                angular=(angular+body_dt*world_inverse.MultiplyVector(torque-Vector3.Cross(angular,world_I.MultiplyVector(angular))))*0.99f;
                pose.position+=body_dt*velocity;
                Quaternion q=pose.rotation;
                Quaternion dq=new Quaternion(angular.x,angular.y,angular.z,0)*q;
                q=new Quaternion(q.x+0.5f*body_dt*dq.x,q.y+0.5f*body_dt*dq.y,q.z+0.5f*body_dt*dq.z,q.w+0.5f*body_dt*dq.w);
                float norm=Mathf.Sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
                pose.rotation=new Quaternion(q.x/norm,q.y/norm,q.z/norm,q.w/norm);
            }
            if (body==0) { cube_v=velocity; cube_w=angular; }
            else { block_v=velocity; block_w=angular; }
        }
    }


    // Update is called once per frame
    void Update ()
    {
        Mesh mesh = GetComponent<MeshFilter> ().mesh;
        Vector3[] X    = mesh.vertices;
        float[,] new_h = new float[size, size];
        float[,] h     = new float[size, size];

        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++) h[i,j]=X[i*size+j].y;

        if (Input.GetKeyDown ("r"))
        {
            Add_Drop(h,UnityEngine.Random.Range(0,size),UnityEngine.Random.Range(0,size),UnityEngine.Random.Range(0.05f,0.15f));
        }

        for(int l=0; l<8; l++)
        {
            Shallow_Wave(old_h, h, new_h);
        }

        for (int i=0; i<size; i++)
        for (int j=0; j<size; j++) X[i*size+j].y=h[i,j];
        mesh.vertices=X;
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();


    }
}
