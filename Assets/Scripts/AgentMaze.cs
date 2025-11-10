using System.Collections.Generic;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;

public class AgentMaze : Agent
{
    [Header("References")]
    public Transform goalTransform;

    [Header("Movement (physics)")]
    public float moveSpeed = 3f;
    public float turnSpeed = 120f;
    public Rigidbody rb;

    [Header("Grid settings")]
    public float cellSize = 1f; // állítsd a quads méretéhez (pl. 1f)
    public Vector2Int gridOrigin = default; // ha kell eltolás
    public float cellSwitchMinDistance = 0.01f; // opcionális holttér a cellaváltási jitter ellen

    [Header("Episode / safety")]
    public float fallYThreshold = -5f; // leesés küszöb

    [Header("Wall collision settings")]
    public float wallHitCooldown = 0.5f; // másodperc, amíg újabb büntetés nem jár
    public float wallBounceForce = 2f;   // visszalökés erő; 0 = nincs visszalökés

    const float REWARD_EXIT = 5f;
    const float REWARD_NEW_CELL = 0.5f;
    const float STEP_PENALTY = -0.01f;
    const float HIT_WALL_PENALTY = -2f;

    Vector3 startPos;
    Quaternion startRot;

    // visited counts: cell index -> number of visits
    Dictionary<Vector2Int, int> visitCounts = new Dictionary<Vector2Int, int>();

    // cell tracking
    Vector2Int currentCell = new Vector2Int(int.MinValue, int.MinValue);
    Vector2Int previousCell = new Vector2Int(int.MinValue, int.MinValue);

    // belső időnyilvántartás az utolsó büntetéshez
    float lastWallHitTime = -999f;

    void Awake()
    {
        if (rb == null) rb = GetComponent<Rigidbody>();
    }

    void Start()
    {
        startPos = transform.position;
        startRot = transform.rotation;

        if (rb != null)
        {
            rb.useGravity = true;
            rb.isKinematic = false;
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
            rb.constraints = RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
        }
    }

    public override void OnEpisodeBegin()
    {
        if (rb != null)
        {
            rb.velocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
        }

        transform.position = startPos;
        transform.rotation = startRot;

        ResetVisitCounts();

        // állítsuk be a currentCell-et az induló pozícióra, de NE növeljük a számlálót.
        currentCell = GetCellIndex(transform.position);
        previousCell = new Vector2Int(int.MinValue, int.MinValue);

#if UNITY_EDITOR
        Debug.Log("Episode begin. Start cell: " + currentCell);
#endif

        lastWallHitTime = -999f;
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        Vector3 rel = goalTransform.position - transform.position;
        sensor.AddObservation(rel.x);
        sensor.AddObservation(rel.z);

        Vector3 f = transform.forward;
        sensor.AddObservation(f.x);
        sensor.AddObservation(f.z);

        float horizSpeed = 0f;
        if (rb != null)
        {
            Vector3 v = rb.velocity; v.y = 0f; horizSpeed = v.magnitude;
        }
        sensor.AddObservation(horizSpeed);
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        int act = actions.DiscreteActions[0];

        Vector3 move = Vector3.zero;
        float angular = 0f;

        switch (act)
        {
            case 0: break;
            case 1: move = transform.forward * moveSpeed; break;
            case 2: move = -transform.forward * moveSpeed; break;
            case 3: angular = -turnSpeed; break;
            case 4: angular = turnSpeed; break;
        }

        if (rb != null)
        {
            Vector3 desiredVel = new Vector3(move.x, rb.velocity.y, move.z);
            rb.velocity = desiredVel;
        }
        else
        {
            transform.position += move * Time.deltaTime;
        }

        if (Mathf.Abs(angular) > 0.01f)
        {
            transform.Rotate(Vector3.up, angular * Time.deltaTime);
        }

        AddReward(STEP_PENALTY);

        // ha valóban cellaváltás történt (és ez az első látogatás az adott cellára), adj jutalmat
        if (MarkVisitOnCellChange())
        {
            AddReward(REWARD_NEW_CELL);
        }

        if (transform.position.y < fallYThreshold)
        {
            EndEpisode();
        }
    }

    // csak akkor növeli a számlálót, ha valóban átléptünk egy másik cellába
    // visszatér true-val, ha ez az első látogatás az adott cellára
    bool MarkVisitOnCellChange()
    {
        Vector2Int idx = GetCellIndex(transform.position);

        // ha ugyanazon a cellán maradunk, ne növeljünk
        if (idx == currentCell)
        {
            return false;
        }

        // opcionális: holttér ellenőrzés a jitter-re (ha kell)
        // cell center pozíciója
        Vector3 newCellCenter = new Vector3((idx.x - gridOrigin.x) * cellSize, transform.position.y, (idx.y - gridOrigin.y) * cellSize);
        float distToCenter = Vector3.Distance(new Vector3(transform.position.x, 0f, transform.position.z),
                                              new Vector3(newCellCenter.x, 0f, newCellCenter.z));
        // ha nagyon közel vagyunk a határhoz és a távolság kisebb, mint küszöb, figyelmen kívül hagyhatjuk a váltást
        // (alapértelmezett küszöb 0.01)
        if (distToCenter > 0f && distToCenter < cellSwitchMinDistance)
        {
            // maradjunk az előző cellában (ignore noisy flip)
            return false;
        }

        // tényleges cellaváltás: frissítjük previous/current és növeljük az új cella számlálóját
        previousCell = currentCell;
        currentCell = idx;

        if (visitCounts.ContainsKey(currentCell))
        {
            visitCounts[currentCell] = visitCounts[currentCell] + 1;
        }
        else
        {
            visitCounts[currentCell] = 1;
        }

#if UNITY_EDITOR
        Debug.Log("Visited cell " + currentCell + " count = " + visitCounts[currentCell] + " (previous: " + previousCell + ")");
#endif

        return visitCounts[currentCell] == 1;
    }

    Vector2Int GetCellIndex(Vector3 pos)
    {
        int x = Mathf.FloorToInt((pos.x / cellSize) + 0.5f) + gridOrigin.x;
        int z = Mathf.FloorToInt((pos.z / cellSize) + 0.5f) + gridOrigin.y;
        return new Vector2Int(x, z);
    }

    void OnCollisionEnter(Collision col)
    {
        HandleCollisionOrTrigger(col.gameObject, col.contacts.Length > 0 ? col.contacts[0].normal : Vector3.zero);
    }

    void OnTriggerEnter(Collider other)
    {
        HandleCollisionOrTrigger(other.gameObject, Vector3.zero);
    }

    void HandleCollisionOrTrigger(GameObject obj, Vector3 contactNormal)
    {
        if (obj.CompareTag("GoalWall"))
        {
            AddReward(REWARD_EXIT);
            EndEpisode();
            return;
        }

        if (obj.CompareTag("Wall"))
        {
            if (Time.time - lastWallHitTime >= wallHitCooldown)
            {
                lastWallHitTime = Time.time;
                AddReward(HIT_WALL_PENALTY);
#if UNITY_EDITOR
                Debug.Log("Wall hit penalty applied at time: " + Time.time);
#endif
                if (rb != null && wallBounceForce > 0f)
                {
                    Vector3 away;
                    if (contactNormal != Vector3.zero)
                    {
                        away = -contactNormal;
                    }
                    else
                    {
                        away = (transform.position - obj.transform.position).normalized;
                        away.y = 0f;
                        if (away.sqrMagnitude < 0.01f) away = -transform.forward;
                    }
                    rb.velocity = new Vector3(away.x * wallBounceForce, rb.velocity.y, away.z * wallBounceForce);
                }
            }
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var discrete = actionsOut.DiscreteActions;
        discrete[0] = 0;
        if (Input.GetKey(KeyCode.W)) discrete[0] = 1;
        if (Input.GetKey(KeyCode.S)) discrete[0] = 2;
        if (Input.GetKey(KeyCode.A)) discrete[0] = 3;
        if (Input.GetKey(KeyCode.D)) discrete[0] = 4;
    }

    void OnDrawGizmosSelected()
    {
#if UNITY_EDITOR
        Gizmos.color = Color.green;
        if (visitCounts != null)
        {
            foreach (var kv in visitCounts)
            {
                Vector2Int c = kv.Key;
                Vector3 center = new Vector3((c.x - gridOrigin.x) * cellSize, transform.position.y - 0.1f, (c.y - gridOrigin.y) * cellSize);
                Gizmos.DrawWireCube(center, new Vector3(cellSize, 0.01f, cellSize));
            }
        }
        if (goalTransform != null)
        {
            Gizmos.color = Color.magenta;
            Gizmos.DrawLine(transform.position, goalTransform.position);
        }
#endif
    }

    // segéd API-k

    public int GetVisitCount(Vector2Int idx)
    {
        if (visitCounts.TryGetValue(idx, out int v)) return v;
        return 0;
    }

    public Dictionary<Vector2Int, int> GetAllVisitCounts()
    {
        return new Dictionary<Vector2Int, int>(visitCounts);
    }

    public void ResetVisitCounts()
    {
        visitCounts.Clear();
        currentCell = new Vector2Int(int.MinValue, int.MinValue);
        previousCell = new Vector2Int(int.MinValue, int.MinValue);
    }
}
