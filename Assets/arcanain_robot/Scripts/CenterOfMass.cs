using UnityEngine;

/// <summary>Sets the center of mass, which a prefab cannot store in Unity 2021.3.</summary>
[RequireComponent(typeof(Rigidbody))]
public class CenterOfMass : MonoBehaviour
{
    public Vector3 Local;

    private void Awake()
    {
        GetComponent<Rigidbody>().centerOfMass = Local;
    }
}
