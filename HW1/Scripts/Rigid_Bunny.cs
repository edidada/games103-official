using UnityEngine;

public class Rigid_Bunny : MonoBehaviour
{
    bool launched = false;
    float dt = 0.015f;
    Vector3 v = Vector3.zero;
    Vector3 w = new Vector3(0, 2, 0);
    float mass;
    Matrix4x4 I_ref;
    float linear_decay = 0.999f;
    float angular_decay = 0.98f;
    float restitution = 0.5f;
    float friction = 0.5f;
    Quaternion initialRotation;

    void Start()
    {
        initialRotation = transform.rotation;
        Vector3[] vertices = GetComponent<MeshFilter>().mesh.vertices;
        mass = vertices.Length;
        I_ref = Matrix4x4.zero;
        foreach (Vector3 vertex in vertices)
        {
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                I_ref[row, column] += (row == column ? vertex.sqrMagnitude : 0) - vertex[row] * vertex[column];
        }
        I_ref[3, 3] = 1;
    }

    Matrix4x4 Get_Cross_Matrix(Vector3 value)
    {
        Matrix4x4 cross = Matrix4x4.zero;
        cross[0, 1] = -value.z;
        cross[0, 2] = value.y;
        cross[1, 0] = value.z;
        cross[1, 2] = -value.x;
        cross[2, 0] = -value.y;
        cross[2, 1] = value.x;
        cross[3, 3] = 1;
        return cross;
    }

    void Collision_Impulse(Vector3 planePosition, Vector3 planeNormal)
    {
        Vector3 normal = planeNormal.normalized;
        Matrix4x4 rotation = Matrix4x4.Rotate(transform.rotation);
        Vector3 averageOffset = Vector3.zero;
        int contactCount = 0;
        foreach (Vector3 vertex in GetComponent<MeshFilter>().mesh.vertices)
        {
            Vector3 offset = rotation.MultiplyVector(vertex);
            Vector3 position = transform.position + offset;
            Vector3 velocity = v + Vector3.Cross(w, offset);
            if (Vector3.Dot(position - planePosition, normal) < 0 && Vector3.Dot(velocity, normal) < 0)
            {
                averageOffset += offset;
                contactCount++;
            }
        }
        if (contactCount == 0)
            return;
        averageOffset /= contactCount;
        Vector3 contactVelocity = v + Vector3.Cross(w, averageOffset);
        Vector3 normalVelocity = normal * Vector3.Dot(contactVelocity, normal);
        Vector3 tangentVelocity = contactVelocity - normalVelocity;
        float tangentScale = tangentVelocity.magnitude > 1e-8f
            ? Mathf.Max(0, 1 - friction * (1 + restitution) * normalVelocity.magnitude / tangentVelocity.magnitude)
            : 0;
        Vector3 targetVelocity = -restitution * normalVelocity + tangentScale * tangentVelocity;
        Matrix4x4 inverseInertia = rotation * I_ref.inverse * rotation.transpose;
        Matrix4x4 cross = Get_Cross_Matrix(averageOffset);
        Matrix4x4 angularResponse = cross * inverseInertia * cross;
        Matrix4x4 response = Matrix4x4.zero;
        for (int row = 0; row < 3; row++)
        for (int column = 0; column < 3; column++)
            response[row, column] = (row == column ? 1 / mass : 0) - angularResponse[row, column];
        response[3, 3] = 1;
        Vector3 impulse = response.inverse.MultiplyVector(targetVelocity - contactVelocity);
        v += impulse / mass;
        w += inverseInertia.MultiplyVector(Vector3.Cross(averageOffset, impulse));
    }

    void Update()
    {
        if (Input.GetKeyDown("r"))
        {
            transform.position = new Vector3(0, 0.6f, 0);
            transform.rotation = initialRotation;
            v = Vector3.zero;
            w = new Vector3(0, 2, 0);
            restitution = 0.5f;
            launched = false;
        }
        if (Input.GetKeyDown("l"))
        {
            v = new Vector3(5, 2, 0);
            launched = true;
        }
        if (launched)
        {
            v += new Vector3(0, -9.8f, 0) * dt;
            v *= linear_decay;
        }
        w *= angular_decay;
        if (launched)
        {
            Collision_Impulse(new Vector3(0, 0.01f, 0), new Vector3(0, 1, 0));
            Collision_Impulse(new Vector3(2, 0, 0), new Vector3(-1, 0, 0));
        }
        Vector3 position = transform.position;
        if (launched)
            position += dt * v;
        Quaternion orientation = transform.rotation;
        Quaternion derivative = new Quaternion(w.x, w.y, w.z, 0) * orientation;
        orientation = new Quaternion(orientation.x + 0.5f * dt * derivative.x,
                                     orientation.y + 0.5f * dt * derivative.y,
                                     orientation.z + 0.5f * dt * derivative.z,
                                     orientation.w + 0.5f * dt * derivative.w);
        float norm = Mathf.Sqrt(orientation.x * orientation.x + orientation.y * orientation.y
                             + orientation.z * orientation.z + orientation.w * orientation.w);
        transform.position = position;
        transform.rotation = new Quaternion(orientation.x / norm, orientation.y / norm,
                                             orientation.z / norm, orientation.w / norm);
    }
}
