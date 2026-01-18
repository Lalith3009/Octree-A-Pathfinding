using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// FLY TO - Autonomous agent that navigates through 3D space using the octree.
/// 
/// USAGE:
/// 1. Attach to a flying agent GameObject
/// 2. Reference the octree GameObject (must have CreateOctree component)
/// 3. Reference a goal position GameObject
/// 4. Press SPACE to navigate to the goal
/// 
/// NAVIGATION FLOW:
/// ┌─────────────────────────────────────────────────────────────┐
/// │  1. User presses SPACE                                      │
/// │  2. Find which octree cell contains current position        │
/// │  3. Find which octree cell contains the goal                │
/// │  4. Run A* from current cell to goal cell                   │
/// │  5. Follow resulting waypoint path                          │
/// └─────────────────────────────────────────────────────────────┘
/// 
/// MOVEMENT BEHAVIOR:
/// - Smooth rotation toward next waypoint (Slerp interpolation)
/// - Constant forward speed along facing direction
/// - Automatic waypoint advancement when close enough (within accuracy)
/// 
/// PATH VISUALIZATION (in Scene view):
/// - Cyan lines: Path segments
/// - Cyan spheres: Waypoints
/// - Green sphere: Final destination
/// - Magenta sphere: Current target waypoint
/// </summary>
public class FlyTo : MonoBehaviour
{
    // ==========================================
    // MOVEMENT SETTINGS
    // ==========================================
    
    [Header("Movement Settings")]
    [Tooltip("Forward movement speed in units per second")]
    [SerializeField] 
    private float speed = 20.0f;

    [Tooltip("Distance threshold to consider waypoint reached")]
    [SerializeField] 
    private float accuracy = 1.0f;

    [Tooltip("Rotation interpolation speed (higher = faster turning)")]
    [SerializeField] 
    private float rotSpeed = 15.0f;

    // ==========================================
    // REFERENCES
    // ==========================================
    
    [Header("References")]
    [Tooltip("GameObject with CreateOctree component attached")]
    public GameObject octree;

    [Tooltip("Target position to fly toward (drag a GameObject here)")]
    public GameObject goalPosition;

    // ==========================================
    // INTERNAL STATE
    // ==========================================
    
    // Reference to the navigation graph
    private Graph graph;
    
    // Reference to the octree structure
    private Octree ot;
    
    // Current path as list of nodes to visit
    private List<Node> pathList = new List<Node>();
    
    // Index of current waypoint we're moving toward
    private int currentWP = 0;
    
    // Cached position of current target
    private Vector3 currentGoal;
    
    // Flag to track if we're currently navigating
    private bool isNavigating = false;

    // ==========================================
    // DEBUG SETTINGS
    // ==========================================
    
    [Header("Debug Settings")]
    [Tooltip("Show path visualization in Scene view")]
    public bool showPathGizmos = true;
    
    [Tooltip("Log debug messages to console")]
    public bool debugLogging = true;

    // ==========================================
    // UNITY LIFECYCLE
    // ==========================================

    void Start()
    {
        // Delay initialization to ensure octree is built first
        // The octree builds in its own Start(), so we wait a frame
        Invoke(nameof(Initialize), 0.5f);
    }

    /// <summary>
    /// Initializes references to the octree and graph.
    /// Called after a short delay to ensure octree is ready.
    /// </summary>
    void Initialize()
    {
        if (octree == null)
        {
            Debug.LogError("FlyTo: No octree GameObject assigned!");
            return;
        }

        CreateOctree octreeComponent = octree.GetComponent<CreateOctree>();
        
        if (octreeComponent == null)
        {
            Debug.LogError("FlyTo: Octree GameObject doesn't have CreateOctree component!");
            return;
        }

        graph = octreeComponent.waypoints;
        ot = octreeComponent.ot;

        if (debugLogging)
        {
            Debug.Log("FlyTo: Initialized successfully. Press SPACE to navigate.");
        }
    }

    void Update()
    {
        // Don't process input until initialized
        if (ot == null) return;

        // Press SPACE to navigate to goal
        if (Input.GetKeyDown(KeyCode.Space))
        {
            NavigateToGoal();
        }

        // Press ESCAPE to cancel navigation
        if (Input.GetKeyDown(KeyCode.Escape))
        {
            CancelNavigation();
        }
    }

    void LateUpdate()
    {
        // Skip if not ready or not navigating
        if (graph == null || !isNavigating) return;
        if (pathList.Count == 0 || currentWP >= pathList.Count) return;

        // Get current target waypoint
        OctreeNode currentTarget = GetPathPoint(currentWP);
        if (currentTarget == null) return;

        Vector3 targetPos = currentTarget.nodeBounds.center;

        // Check if we've reached current waypoint
        float distanceToTarget = Vector3.Distance(targetPos, transform.position);
        
        if (distanceToTarget <= accuracy)
        {
            currentWP++;

            if (debugLogging)
            {
                Debug.Log($"FlyTo: Reached waypoint {currentWP}/{pathList.Count}");
            }

            // Check if we've completed the path
            if (currentWP >= pathList.Count)
            {
                OnPathComplete();
                return;
            }
        }

        // Move toward current waypoint
        MoveTowardWaypoint();
    }

    // ==========================================
    // NAVIGATION METHODS
    // ==========================================

    /// <summary>
    /// Initiates navigation to the goal position.
    /// Called when user presses SPACE.
    /// </summary>
    public void NavigateToGoal()
    {
        if (goalPosition == null)
        {
            Debug.LogError("FlyTo: No goal position assigned!");
            return;
        }

        Vector3 targetPos = goalPosition.transform.position;
        NavigateToPosition(targetPos);
    }

    /// <summary>
    /// Navigates to a specific world position.
    /// Can be called programmatically with any Vector3.
    /// </summary>
    /// <param name="targetPosition">World position to navigate to</param>
    public void NavigateToPosition(Vector3 targetPosition)
    {
        if (ot == null)
        {
            Debug.LogError("FlyTo: Octree not initialized yet!");
            return;
        }

        // Find which octree cell contains the goal
        int destinationId = ot.AddDestination(targetPosition);
        
        if (destinationId == -1)
        {
            Debug.LogWarning("FlyTo: Goal position is not in navigable space (inside an obstacle?)");
            return;
        }

        // Find which octree cell contains our current position
        int startId = ot.AddDestination(transform.position);
        
        if (startId == -1)
        {
            Debug.LogWarning("FlyTo: Current position is not in navigable space!");
            return;
        }

        // Get the graph nodes
        Node startNode = graph.FindNode(startId);
        Node destinationNode = graph.FindNode(destinationId);

        if (startNode == null || destinationNode == null)
        {
            Debug.LogError("FlyTo: Could not find start or destination node in graph");
            return;
        }

        // Run A* pathfinding
        bool pathFound = graph.AStar(
            startNode.octreeNode, 
            destinationNode.octreeNode, 
            pathList
        );

        if (pathFound)
        {
            // Create a final goal node for the exact target position
            // (The path goes to cell centers, but we want to end at exact position)
            Bounds finalBounds = new Bounds(targetPosition, Vector3.one);
            OctreeNode finalOctreeNode = new OctreeNode(finalBounds, 1.0f, null);
            Node finalGoal = new Node(finalOctreeNode);
            pathList.Add(finalGoal);

            // Start navigation
            currentWP = 0;
            isNavigating = true;

            if (debugLogging)
            {
                Debug.Log($"FlyTo: Path found with {pathList.Count} waypoints. Starting navigation.");
            }
        }
        else
        {
            Debug.LogWarning("FlyTo: No path found to destination!");
            isNavigating = false;
        }
    }

    /// <summary>
    /// Cancels current navigation and stops the agent.
    /// </summary>
    public void CancelNavigation()
    {
        isNavigating = false;
        pathList.Clear();
        currentWP = 0;

        if (debugLogging)
        {
            Debug.Log("FlyTo: Navigation cancelled.");
        }
    }

    /// <summary>
    /// Called when the agent reaches the final destination.
    /// </summary>
    private void OnPathComplete()
    {
        isNavigating = false;
        
        if (debugLogging)
        {
            Debug.Log("FlyTo: Reached destination!");
        }

        // Optional: Trigger an event or callback here
        // OnDestinationReached?.Invoke();
    }

    /// <summary>
    /// Moves the agent toward the current waypoint.
    /// Uses smooth rotation and constant forward speed.
    /// </summary>
    private void MoveTowardWaypoint()
    {
        if (currentWP >= pathList.Count) return;

        currentGoal = GetPathPoint(currentWP).nodeBounds.center;

        // Calculate direction to target
        Vector3 direction = currentGoal - transform.position;

        if (direction != Vector3.zero)
        {
            // Smooth rotation toward target
            Quaternion targetRotation = Quaternion.LookRotation(direction);
            transform.rotation = Quaternion.Slerp(
                transform.rotation,
                targetRotation,
                Time.deltaTime * rotSpeed
            );
        }

        // Move forward along current facing direction
        transform.Translate(0, 0, speed * Time.deltaTime);
    }

    // ==========================================
    // PATH ACCESS METHODS
    // ==========================================

    /// <summary>
    /// Returns the total number of waypoints in current path.
    /// </summary>
    public int GetPathLength()
    {
        return pathList.Count;
    }

    /// <summary>
    /// Gets the OctreeNode at the specified path index.
    /// </summary>
    /// <param name="index">Index in the path (0 = start)</param>
    /// <returns>OctreeNode at that position, or null if invalid index</returns>
    public OctreeNode GetPathPoint(int index)
    {
        if (index < 0 || index >= pathList.Count) return null;
        return pathList[index].octreeNode;
    }

    /// <summary>
    /// Returns the current waypoint index.
    /// </summary>
    public int GetCurrentWaypointIndex()
    {
        return currentWP;
    }

    /// <summary>
    /// Returns whether the agent is currently navigating.
    /// </summary>
    public bool IsNavigating()
    {
        return isNavigating;
    }

    /// <summary>
    /// Returns the remaining distance to destination (approximate).
    /// </summary>
    public float GetRemainingDistance()
    {
        if (!isNavigating || pathList.Count == 0) return 0f;

        float distance = 0f;
        Vector3 currentPos = transform.position;

        for (int i = currentWP; i < pathList.Count; i++)
        {
            Vector3 waypointPos = pathList[i].octreeNode.nodeBounds.center;
            distance += Vector3.Distance(currentPos, waypointPos);
            currentPos = waypointPos;
        }

        return distance;
    }

    // ==========================================
    // DEBUG VISUALIZATION
    // ==========================================

    /// <summary>
    /// Draws the current path in the Scene view using Gizmos.
    /// Enable "Gizmos" in Scene view to see visualization.
    /// </summary>
    void OnDrawGizmos()
    {
        if (!showPathGizmos || pathList == null || pathList.Count == 0) return;

        // Draw path segments
        Gizmos.color = Color.cyan;
        for (int i = 0; i < pathList.Count - 1; i++)
        {
            Vector3 from = pathList[i].octreeNode.nodeBounds.center;
            Vector3 to = pathList[i + 1].octreeNode.nodeBounds.center;
            
            Gizmos.DrawLine(from, to);
            Gizmos.DrawWireSphere(from, 0.5f);
        }

        // Draw final destination (green)
        if (pathList.Count > 0)
        {
            Vector3 finalPos = pathList[pathList.Count - 1].octreeNode.nodeBounds.center;
            Gizmos.color = Color.green;
            Gizmos.DrawWireSphere(finalPos, 1f);
        }

        // Draw current target waypoint (magenta)
        if (currentWP < pathList.Count)
        {
            Gizmos.color = Color.magenta;
            Vector3 currentTargetPos = GetPathPoint(currentWP).nodeBounds.center;
            Gizmos.DrawWireSphere(currentTargetPos, 0.75f);
            
            // Draw line from agent to current target
            Gizmos.DrawLine(transform.position, currentTargetPos);
        }

        // Draw start position (blue)
        if (pathList.Count > 0)
        {
            Gizmos.color = Color.blue;
            Gizmos.DrawWireSphere(pathList[0].octreeNode.nodeBounds.center, 0.75f);
        }
    }
}
