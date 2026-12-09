using System;
using UnityEditor;
using UnityEngine;
using Debug = UnityEngine.Debug;

/// <summary>Offline range regressions; never publishes obstacle data or movement.</summary>
public static class DepthSensorVerification
{
    public static void Verify()
    {
        VerifyBackfacesAndRestoration();
        VerifyRecordedDoorwayRay();
        Debug.Log("DEPTH_SENSOR_VERIFICATION_PASS");
    }

    static void Require(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    static void VerifyBackfacesAndRestoration()
    {
        var drone = new GameObject("Range fixture drone");
        var cameraObject = new GameObject("Range fixture camera");
        var surface = new GameObject("Back-facing opaque surface");
        var occluder = new GameObject("Nearer opaque surface");
        var mesh = new Mesh();
        bool originalBackfaces = Physics.queriesHitBackfaces;
        try
        {
            var camera = cameraObject.AddComponent<Camera>();
            camera.enabled = false;
            camera.fieldOfView = 90;
            camera.aspect = 1;
            camera.transform.position = new Vector3(-100,100,-100);
            surface.transform.position = camera.transform.position + Vector3.forward*3;
            mesh.vertices = new[] {new Vector3(-2,-2,0),new Vector3(2,-2,0),
                                   new Vector3(2,2,0),new Vector3(-2,2,0)};
            mesh.triangles = new[] {0,1,2,0,2,3}; // Normal faces away from the sensor.
            surface.AddComponent<MeshCollider>().sharedMesh = mesh;
            Physics.queriesHitBackfaces = false;
            Physics.SyncTransforms();
            Require(!Physics.Raycast(camera.transform.position,Vector3.forward,4),
                "The baseline ray must reproduce backface rejection.");
            var frame = new RgbDepthFrame(17,17,Array.Empty<byte>(),new float[17*17],0,
                camera.transform.position,camera.transform.rotation);
            PhysicsObstacleDepth.Measure(frame,camera,drone.transform);
            Require(Mathf.Abs(frame.DepthMetres[8*17+8]-3)<.001f,
                "A solid back-facing surface must produce its actual optical range.");
            Require(!Physics.queriesHitBackfaces,"Acquisition must restore disabled backface queries.");
            Physics.queriesHitBackfaces = true;
            PhysicsObstacleDepth.Measure(frame,camera,drone.transform);
            Require(Physics.queriesHitBackfaces,"Acquisition must also restore enabled backface queries.");
            occluder.transform.position = camera.transform.position + Vector3.forward*2;
            occluder.AddComponent<BoxCollider>().size = new Vector3(4,4,.1f);
            Physics.SyncTransforms();
            PhysicsObstacleDepth.Measure(frame,camera,drone.transform);
            Require(Mathf.Abs(frame.DepthMetres[8*17+8]-1.95f)<.001f,
                "The nearer surface must still occlude a farther back-facing surface.");
            var own = drone.AddComponent<BoxCollider>();
            Physics.queriesHitBackfaces = false;
            bool failed = false;
            try { PhysicsObstacleDepth.Measure(frame,null,drone.transform); }
            catch (NullReferenceException) { failed = true; }
            Require(failed && own.enabled && !Physics.queriesHitBackfaces,
                "An acquisition exception must restore colliders and query state.");
        }
        finally
        {
            Physics.queriesHitBackfaces = originalBackfaces;
            UnityEngine.Object.DestroyImmediate(surface);
            UnityEngine.Object.DestroyImmediate(occluder);
            UnityEngine.Object.DestroyImmediate(cameraObject);
            UnityEngine.Object.DestroyImmediate(drone);
            UnityEngine.Object.DestroyImmediate(mesh);
        }
    }

    static void VerifyRecordedDoorwayRay()
    {
        const string model = "Assets/UnityWarehouseSceneHDRP/Scene_Warehouse/Background/Models/Building.fbx";
        Mesh mesh = null;
        foreach (var asset in AssetDatabase.LoadAllAssetsAtPath(model))
        {
            if (!(asset is Mesh candidate)) continue;
            AssetDatabase.TryGetGUIDAndLocalFileIdentifier(candidate,out string guid,out long id);
            if (id==1963123257217296553) mesh=candidate;
        }
        Require(mesh != null,"The recorded screw mesh must be available for this offline regression.");
        var warehouse = new GameObject("Offline warehouse transform");
        var surface = new GameObject("Recorded thin mesh");
        var drone = new GameObject("Offline sensor root");
        var cameraObject = new GameObject("Offline calibrated lens");
        bool originalBackfaces = Physics.queriesHitBackfaces;
        try
        {
            warehouse.transform.SetPositionAndRotation(new Vector3(68,0,174.5f),
                new Quaternion(0,1,0,-4.371139e-8f));
            surface.transform.SetParent(warehouse.transform,false);
            surface.transform.localRotation = new Quaternion(2.1855694e-8f,0,0,1);
            surface.transform.localScale = Vector3.one*2.012611f;
            surface.AddComponent<MeshCollider>().sharedMesh = mesh;
            drone.transform.position = new Vector3(34.625f,3.125f,109.625f);
            var camera = cameraObject.AddComponent<Camera>();
            camera.enabled = false;
            camera.fieldOfView = 90;
            camera.aspect = 320f/240f;
            camera.transform.SetPositionAndRotation(drone.transform.position+Vector3.down*.5f,
                Quaternion.LookRotation(Vector3.right,Vector3.up));
            var frame = new RgbDepthFrame(320,240,Array.Empty<byte>(),new float[320*240],0,
                camera.transform.position,camera.transform.rotation);
            Physics.queriesHitBackfaces = false;
            PhysicsObstacleDepth.Measure(frame,camera,drone.transform,4);
            Require(Mathf.Abs(frame.DepthMetres[132*320+156]-1.28008f)<.001f,
                "Recorded view 13 must see the screw before the surface at 12.816 m.");
            Require(!Physics.queriesHitBackfaces,"Doorway sensing must not alter flight physics settings.");

        }
        finally
        {
            Physics.queriesHitBackfaces = originalBackfaces;
            UnityEngine.Object.DestroyImmediate(warehouse);
            UnityEngine.Object.DestroyImmediate(cameraObject);
            UnityEngine.Object.DestroyImmediate(drone);
        }
    }

}
