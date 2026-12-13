using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using System;
using System.IO;

public class FVM : MonoBehaviour
{
    float dt             = 0.003f;
    float mass             = 1;
    float stiffness_0    = 20000.0f;
    float stiffness_1     = 5000.0f;
    float damp            = 0.999f;

    int[]         Tet;
    int tet_number;            //The number of tetrahedra

    Vector3[]     Force;
    Vector3[]     V;
    Vector3[]     X;
    int number;                //The number of vertices

    Matrix4x4[] inv_Dm;

    //For Laplacian smoothing.
    Vector3[]   V_sum;
    int[]        V_num;

    SVD svd = new SVD();
    float[] rest_volume;
    float smoothing_blend = 0.5f;
    float restitution = 0.5f;
    float friction = 0.5f;
    // Switch in the Inspector to compare the bonus against the direct StVK form.
    public bool usePrincipalStretchStress = false;

    // Start is called before the first frame update
    void Start()
    {
        // FILO IO: Read the house model from files.
        // The model is from Jonathan Schewchuk's Stellar lib.
        {
            string fileContent = File.ReadAllText("Assets/house2.ele");
            string[] Strings = fileContent.Split(new char[]{' ', '\t', '\r', '\n'}, StringSplitOptions.RemoveEmptyEntries);

            tet_number=int.Parse(Strings[0]);
            Tet = new int[tet_number*4];

            for(int tet=0; tet<tet_number; tet++)
            {
                Tet[tet*4+0]=int.Parse(Strings[tet*5+4])-1;
                Tet[tet*4+1]=int.Parse(Strings[tet*5+5])-1;
                Tet[tet*4+2]=int.Parse(Strings[tet*5+6])-1;
                Tet[tet*4+3]=int.Parse(Strings[tet*5+7])-1;
            }
        }
        {
            string fileContent = File.ReadAllText("Assets/house2.node");
            string[] Strings = fileContent.Split(new char[]{' ', '\t', '\r', '\n'}, StringSplitOptions.RemoveEmptyEntries);
            number = int.Parse(Strings[0]);
            X = new Vector3[number];
               for(int i=0; i<number; i++)
               {
                   X[i].x=float.Parse(Strings[i*5+5])*0.4f;
                   X[i].y=float.Parse(Strings[i*5+6])*0.4f;
                   X[i].z=float.Parse(Strings[i*5+7])*0.4f;
               }
            //Centralize the model.
            Vector3 center=Vector3.zero;
            for(int i=0; i<number; i++)        center+=X[i];
            center=center/number;
            for(int i=0; i<number; i++)
            {
                X[i]-=center;
                float temp=X[i].y;
                X[i].y=X[i].z;
                X[i].z=temp;
            }
        }
        /*tet_number=1;
        Tet = new int[tet_number*4];
        Tet[0]=0;
        Tet[1]=1;
        Tet[2]=2;
        Tet[3]=3;

        number=4;
        X = new Vector3[number];
        V = new Vector3[number];
        Force = new Vector3[number];
        X[0]= new Vector3(0, 0, 0);
        X[1]= new Vector3(1, 0, 0);
        X[2]= new Vector3(0, 1, 0);
        X[3]= new Vector3(0, 0, 1);*/


        //Create triangle mesh.
           Vector3[] vertices = new Vector3[tet_number*12];
        int vertex_number=0;
        for(int tet=0; tet<tet_number; tet++)
        {
            vertices[vertex_number++]=X[Tet[tet*4+0]];
            vertices[vertex_number++]=X[Tet[tet*4+2]];
            vertices[vertex_number++]=X[Tet[tet*4+1]];

            vertices[vertex_number++]=X[Tet[tet*4+0]];
            vertices[vertex_number++]=X[Tet[tet*4+3]];
            vertices[vertex_number++]=X[Tet[tet*4+2]];

            vertices[vertex_number++]=X[Tet[tet*4+0]];
            vertices[vertex_number++]=X[Tet[tet*4+1]];
            vertices[vertex_number++]=X[Tet[tet*4+3]];

            vertices[vertex_number++]=X[Tet[tet*4+1]];
            vertices[vertex_number++]=X[Tet[tet*4+2]];
            vertices[vertex_number++]=X[Tet[tet*4+3]];
        }

        int[] triangles = new int[tet_number*12];
        for(int t=0; t<tet_number*4; t++)
        {
            triangles[t*3+0]=t*3+0;
            triangles[t*3+1]=t*3+1;
            triangles[t*3+2]=t*3+2;
        }
        Mesh mesh = GetComponent<MeshFilter> ().mesh;
        mesh.vertices  = vertices;
        mesh.triangles = triangles;
        mesh.RecalculateNormals ();


        V       = new Vector3[number];
        Force = new Vector3[number];
        V_sum = new Vector3[number];
        V_num = new int[number];

        inv_Dm = new Matrix4x4[tet_number];
        rest_volume = new float[tet_number];
        for (int tet=0; tet<tet_number; tet++)
        {
            Matrix4x4 Dm = Build_Edge_Matrix(tet);
            float determinant = Determinant3(Dm);
            if (Mathf.Abs(determinant)<1e-12f)
                throw new InvalidDataException("Degenerate reference tetrahedron: "+tet);
            inv_Dm[tet] = Dm.inverse;
            rest_volume[tet] = Mathf.Abs(determinant)/6;
        }
    }

    Matrix4x4 Build_Edge_Matrix(int tet)
    {
        Matrix4x4 ret=Matrix4x4.zero;
        Vector3 origin = X[Tet[tet*4]];
        for (int column=0; column<3; column++)
        {
            Vector3 edge = X[Tet[tet*4+column+1]]-origin;
            for (int row=0; row<3; row++) ret[row,column]=edge[row];
        }
        // Homogeneous embedding keeps Unity's 4x4 inverse nonsingular.
        ret[3,3]=1;

        return ret;
    }

    float Determinant3(Matrix4x4 A)
    {
        return A[0,0]*(A[1,1]*A[2,2]-A[1,2]*A[2,1])
            -A[0,1]*(A[1,0]*A[2,2]-A[1,2]*A[2,0])
            +A[0,2]*(A[1,0]*A[2,1]-A[1,1]*A[2,0]);
    }

    Matrix4x4 First_PK_Stress(Matrix4x4 F)
    {
        if (usePrincipalStretchStress)
        {
            float norm_squared=0;
            for (int row=0; row<3; row++)
            for (int column=0; column<3; column++) norm_squared+=F[row,column]*F[row,column];
            // The exact collapsed state has zero first PK stress; the provided
            // approximate SVD uses divisions that are undefined for the zero matrix.
            if (norm_squared==0) return Matrix4x4.zero;
            Matrix4x4 U=Matrix4x4.zero, sigma=Matrix4x4.zero, W=Matrix4x4.zero;
            svd.svd(F,ref U,ref sigma,ref W);
            float strain_trace=0;
            for (int i=0; i<3; i++) strain_trace+=0.5f*(sigma[i,i]*sigma[i,i]-1);
            Matrix4x4 diagonal=Matrix4x4.zero;
            for (int i=0; i<3; i++)
            {
                float stretch=sigma[i,i];
                // Signed stretches are retained, including inverted tetrahedra.
                diagonal[i,i]=stretch*(stiffness_1*(stretch*stretch-1)+stiffness_0*strain_trace);
            }
            return U*diagonal*W.transpose;
        }
        Matrix4x4 C=F.transpose*F;
        Matrix4x4 green=Matrix4x4.zero;
        float trace=0;
        for (int row=0; row<3; row++)
        for (int column=0; column<3; column++)
            green[row,column]=0.5f*(C[row,column]-(row==column ? 1 : 0));
        for (int i=0; i<3; i++) trace+=green[i,i];
        Matrix4x4 second_PK=Matrix4x4.zero;
        for (int row=0; row<3; row++)
        for (int column=0; column<3; column++)
            second_PK[row,column]=2*stiffness_1*green[row,column]+(row==column ? stiffness_0*trace : 0);
        return F*second_PK;
    }

    void Accumulate_Elastic_Forces()
    {
        for (int tet=0; tet<tet_number; tet++)
        {
            Matrix4x4 F=Build_Edge_Matrix(tet)*inv_Dm[tet];
            Matrix4x4 H=First_PK_Stress(F)*inv_Dm[tet].transpose;
            Vector3 total=Vector3.zero;
            for (int column=0; column<3; column++)
            {
                Vector3 force=-rest_volume[tet]*new Vector3(H[0,column],H[1,column],H[2,column]);
                Force[Tet[tet*4+column+1]]+=force;
                total+=force;
            }
            Force[Tet[tet*4]]-=total;
        }
    }

    void Smooth_Velocities()
    {
        Array.Clear(V_sum,0,number);
        Array.Clear(V_num,0,number);
        // Incidence-weighted neighbors, accumulated directly from tetrahedra.
        // No adjacency list is built; repeated neighbors retain their incidence.
        for (int tet=0; tet<tet_number; tet++)
        for (int i=0; i<4; i++)
        for (int j=0; j<4; j++)
            if (i!=j)
            {
                int vertex=Tet[tet*4+i];
                V_sum[vertex]+=V[Tet[tet*4+j]];
                V_num[vertex]++;
            }
        for (int i=0; i<number; i++)
            if (V_num[i]>0) V[i]=(1-smoothing_blend)*V[i]+smoothing_blend*V_sum[i]/V_num[i];
    }

    void Floor_Collision(int i)
    {
        if (X[i].y>=-3) return;
        X[i].y=-3;
        if (V[i].y>=0) return;
        float incoming=-V[i].y;
        Vector3 tangent=new Vector3(V[i].x,0,V[i].z);
        float speed=tangent.magnitude;
        float scale=speed>1e-8f ? Mathf.Max(0,1-friction*(1+restitution)*incoming/speed) : 0;
        V[i]=scale*tangent+new Vector3(0,restitution*incoming,0);
    }


    void _Update()
    {
        // Jump up.
        if(Input.GetKeyDown(KeyCode.Space))
        {
            for(int i=0; i<number; i++)
                V[i].y+=0.2f;
        }

        for(int i=0 ;i<number; i++)
        {
            Force[i]=mass*new Vector3(0,-9.8f,0);
        }

        Accumulate_Elastic_Forces();
        for (int i=0; i<number; i++) V[i]=(V[i]+dt*Force[i]/mass)*damp;
        Smooth_Velocities();

        for(int i=0; i<number; i++)
        {
            X[i]+=dt*V[i];
            Floor_Collision(i);
        }
    }

    // Update is called once per frame
    void Update()
    {
        for(int l=0; l<10; l++)
             _Update();

        // Dump the vertex array for rendering.
        Vector3[] vertices = new Vector3[tet_number*12];
        int vertex_number=0;
        for(int tet=0; tet<tet_number; tet++)
        {
            vertices[vertex_number++]=X[Tet[tet*4+0]];
            vertices[vertex_number++]=X[Tet[tet*4+2]];
            vertices[vertex_number++]=X[Tet[tet*4+1]];
            vertices[vertex_number++]=X[Tet[tet*4+0]];
            vertices[vertex_number++]=X[Tet[tet*4+3]];
            vertices[vertex_number++]=X[Tet[tet*4+2]];
            vertices[vertex_number++]=X[Tet[tet*4+0]];
            vertices[vertex_number++]=X[Tet[tet*4+1]];
            vertices[vertex_number++]=X[Tet[tet*4+3]];
            vertices[vertex_number++]=X[Tet[tet*4+1]];
            vertices[vertex_number++]=X[Tet[tet*4+2]];
            vertices[vertex_number++]=X[Tet[tet*4+3]];
        }
        Mesh mesh = GetComponent<MeshFilter> ().mesh;
        mesh.vertices  = vertices;
        mesh.RecalculateNormals ();
        mesh.RecalculateBounds ();
    }
}
