using UnityEngine;

public class Rigid_Bunny_by_Shape_Matching : MonoBehaviour
{
    public bool launched = false;
    Vector3[] X;
    Vector3[] Q;
    Vector3[] V;
    Matrix4x4 QQt = Matrix4x4.zero;
    Vector3 initialPosition;
    Matrix4x4 initialRotation;

    void Start()
    {
        Mesh mesh = GetComponent<MeshFilter>().mesh;
        V = new Vector3[mesh.vertices.Length];
        X = mesh.vertices;
        Q = mesh.vertices;
        initialPosition = transform.position;
        initialRotation = Matrix4x4.Rotate(transform.rotation);
        Vector3 center = Vector3.zero;
        foreach (Vector3 vertex in Q)
            center += vertex;
        center /= Q.Length;
        for (int index = 0; index < Q.Length; index++)
            Q[index] -= center;
        for (int index = 0; index < Q.Length; index++)
        {
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                QQt[row, column] += Q[index][row] * Q[index][column];
            V[index] = new Vector3(4, 0, 0);
        }
        QQt[3, 3] = 1;
        Update_Mesh(initialPosition, initialRotation, 0);
        transform.position = Vector3.zero;
        transform.rotation = Quaternion.identity;
    }

    Matrix4x4 Get_Rotation(Matrix4x4 F)
    {
        Matrix4x4 C = Matrix4x4.zero;
        for (int ii = 0; ii < 3; ii++)
        for (int jj = 0; jj < 3; jj++)
        for (int kk = 0; kk < 3; kk++)
            C[ii, jj] += F[kk, ii] * F[kk, jj];
        Matrix4x4 C2 = Matrix4x4.zero;
        for (int ii = 0; ii < 3; ii++)
        for (int jj = 0; jj < 3; jj++)
        for (int kk = 0; kk < 3; kk++)
            C2[ii, jj] += C[ii, kk] * C[jj, kk];
        float det = F[0, 0] * F[1, 1] * F[2, 2] + F[0, 1] * F[1, 2] * F[2, 0]
                  + F[1, 0] * F[2, 1] * F[0, 2] - F[0, 2] * F[1, 1] * F[2, 0]
                  - F[0, 1] * F[1, 0] * F[2, 2] - F[0, 0] * F[1, 2] * F[2, 1];
        float I_c = C[0, 0] + C[1, 1] + C[2, 2];
        float I_c2 = I_c * I_c;
        float II_c = 0.5f * (I_c2 - C2[0, 0] - C2[1, 1] - C2[2, 2]);
        float III_c = det * det;
        float k = I_c2 - 3 * II_c;
        Matrix4x4 inv_U = Matrix4x4.zero;
        if (k < 1e-10f)
        {
            float inv_lambda = 1 / Mathf.Sqrt(I_c / 3);
            inv_U[0, 0] = inv_lambda;
            inv_U[1, 1] = inv_lambda;
            inv_U[2, 2] = inv_lambda;
        }
        else
        {
            float l = I_c * (I_c * I_c - 4.5f * II_c) + 13.5f * III_c;
            float k_root = Mathf.Sqrt(k);
            float value = l / (k * k_root);
            if (value < -1.0f) value = -1.0f;
            if (value > 1.0f) value = 1.0f;
            float phi = Mathf.Acos(value);
            float lambda2 = (I_c + 2 * k_root * Mathf.Cos(phi / 3)) / 3.0f;
            float lambda = Mathf.Sqrt(lambda2);
            float III_u = Mathf.Sqrt(III_c);
            if (det < 0) III_u = -III_u;
            float I_u = lambda + Mathf.Sqrt(-lambda2 + I_c + 2 * III_u / lambda);
            float II_u = (I_u * I_u - I_c) * 0.5f;
            float inv_rate, factor;
            inv_rate = 1 / (I_u * II_u - III_u);
            factor = I_u * III_u * inv_rate;
            Matrix4x4 U = Matrix4x4.zero;
            U[0, 0] = factor;
            U[1, 1] = factor;
            U[2, 2] = factor;
            factor = (I_u * I_u - II_u) * inv_rate;
            for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                U[i, j] += factor * C[i, j] - inv_rate * C2[i, j];
            inv_rate = 1 / III_u;
            factor = II_u * inv_rate;
            inv_U[0, 0] = factor;
            inv_U[1, 1] = factor;
            inv_U[2, 2] = factor;
            factor = -I_u * inv_rate;
            for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                inv_U[i, j] += factor * U[i, j] + inv_rate * C[i, j];
        }
        Matrix4x4 R = Matrix4x4.zero;
        for (int ii = 0; ii < 3; ii++)
        for (int jj = 0; jj < 3; jj++)
        for (int kk = 0; kk < 3; kk++)
            R[ii, jj] += F[ii, kk] * inv_U[kk, jj];
        R[3, 3] = 1;
        return R;
    }

    void Update_Mesh(Vector3 center, Matrix4x4 rotation, float inverseStep)
    {
        for (int index = 0; index < Q.Length; index++)
        {
            Vector3 goal = rotation.MultiplyVector(Q[index]) + center;
            V[index] += (goal - X[index]) * inverseStep;
            X[index] = goal;
        }
        Mesh mesh = GetComponent<MeshFilter>().mesh;
        mesh.vertices = X;
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
    }

    void Collision(float inverseStep)
    {
        Vector3[] points = { new Vector3(0, 0.01f, 0), new Vector3(2, 0, 0) };
        Vector3[] normals = { new Vector3(0, 1, 0), new Vector3(-1, 0, 0) };
        for (int index = 0; index < X.Length; index++)
        for (int plane = 0; plane < points.Length; plane++)
        {
            float distance = Vector3.Dot(X[index] - points[plane], normals[plane]);
            if (distance >= 0)
                continue;
            X[index] -= distance * normals[plane];
            float normalSpeed = Vector3.Dot(V[index], normals[plane]);
            if (normalSpeed >= 0)
                continue;
            Vector3 normalVelocity = normalSpeed * normals[plane];
            Vector3 tangentVelocity = V[index] - normalVelocity;
            float tangentScale = tangentVelocity.magnitude > 1e-8f
                ? Mathf.Max(0, 1 - 0.5f * 1.5f * Mathf.Abs(normalSpeed) / tangentVelocity.magnitude)
                : 0;
            V[index] = -0.5f * normalVelocity + tangentScale * tangentVelocity;
        }
    }

    void Update()
    {
        float step = 0.015f;
        if (Input.GetKeyDown("r"))
        {
            for (int index = 0; index < V.Length; index++)
                V[index] = new Vector3(4, 0, 0);
            Update_Mesh(initialPosition, initialRotation, 0);
            launched = false;
        }
        if (Input.GetKeyDown("l"))
            launched = true;
        if (!launched)
            return;
        for (int index = 0; index < V.Length; index++)
        {
            V[index] = (V[index] + new Vector3(0, -9.8f, 0) * step) * 0.999f;
            X[index] += V[index] * step;
        }
        Collision(1 / step);
        Vector3 center = Vector3.zero;
        foreach (Vector3 vertex in X)
            center += vertex;
        center /= X.Length;
        Matrix4x4 covariance = Matrix4x4.zero;
        for (int index = 0; index < X.Length; index++)
        {
            Vector3 relative = X[index] - center;
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                covariance[row, column] += relative[row] * Q[index][column];
        }
        covariance[3, 3] = 1;
        Matrix4x4 rotation = Get_Rotation(covariance * QQt.inverse);
        Update_Mesh(center, rotation, 1 / step);
    }
}
