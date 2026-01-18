using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// CREATE OCTREE - Unity MonoBehaviour that builds and manages the octree navigation system.
/// 
/// PURPOSE:
/// This is the main entry point for the pathfinding system. It:
/// 1. Collects all obstacle GameObjects in the scene
/// 2. Builds an Octree spatial partition from them
/// 3. Creates a navigation Graph from empty octree cells
/// 4. Provides visualization for debugging
/// 
/// USAGE:
/// ┌────────────────────────────────────────────────────────────────┐
/// │  1. Create an empty GameObject in your scene                   │
/// │  2. Attach this CreateOctree script to it                      │
/// │  3. Drag all obstacle GameObjects into the worldObjects array  │
/// │  4. Adjust nodeMinSize based on your needs                     │
/// │  5. Press Play - octree builds automatically in Start()        │
/// └────────────────────────────────────────────────────────────────┘
/// 
/// INSPECTOR SETTINGS:
/// 
/// [World Objects]
/// - Array of all GameObjects that are obstacles/walls
/// - Each must have a Collider component
/// - These define where the agent CANNOT go
/// 
/// [Node Min Size]
/// - Controls how small octree cells can subdivide
/// - Smaller = more precise navigation, more memory/processing
/// - Larger = faster, less precise, coarser paths
/// - Recommended: 1/10 of your smallest corridor width
/// 
/// EXAMPLE VALUES:
/// ┌─────────────────┬──────────────┬─────────────────────────────┐
/// │ Node Min Size   │ Best For     │ Trade-off                   │
/// ├─────────────────┼──────────────┼─────────────────────────────┤
/// │ 1-2             │ Indoor/tight │ Very precise, slow build    │
/// │ 5-10            │ Mixed areas  │ Balanced (recommended)      │
/// │ 20-50           │ Large open   │ Fast build, coarse paths    │
/// └─────────────────┴──────────────┴─────────────────────────────┘
/// 
/// VISUALIZATION (Scene View with Gizmos enabled):
/// - Green wireframes: Octree cell boundaries
/// - Red solid cubes: Obstacles/objects
/// - Blue transparent: Cells containing objects (blocked)
/// - Yellow spheres: Navigation waypoints (empty cells)
/// - Red lines: Navigation connections between waypoints
/// 
/// RUNTIME CONTROLS:
/// - Press 'R' to rebuild the octree (useful after moving obstacles)
/// </summary>
public class CreateOctree : MonoBehaviour
{
    // ==========================================
    // INSPECTOR CONFIGURATION
    // ==========================================

    [Header("World Configuration")]
    [Tooltip("All obstacle GameObjects to include in the octree. Each must have a Collider component.")]
    public GameObject[] worldObjects;

    [Tooltip("Minimum octree cell size. Smaller = more precise but slower. Larger = faster but coarser.")]
    [Range(1, 50)]
    public int nodeMinSize = 5;

    // ==========================================
    // RUNTIME REFERENCES (Read-only in Inspector)
    // ==========================================

    [Header("Runtime References (Auto-populated)")]
    [Tooltip("The built Octree structure")]
    public Octree ot;

    [Tooltip("The navigation graph built from empty octree cells")]
    public Graph waypoints;

    // ==========================================
    // DEBUG SETTINGS
    // ==========================================

    [Header("Debug Visualization")]
    [Tooltip("Draw octree cell boundaries in Scene view")]
    public bool drawOctree = true;

    [Tooltip("Draw navigation graph (nodes and edges) in Scene view")]
    public bool drawGraph = true;

    [Tooltip("Log build statistics to console")]
    public bool logBuildStats = true;

    // ==========================================
    // UNITY LIFECYCLE
    // ==========================================

    /// <summary>
    /// Called when the game starts.
    /// Automatically builds the octree and navigation graph.
    /// </summary>
    void Start()
    {
        BuildOctree();
    }

    /// <summary>
    /// Called every frame.
    /// Listens for rebuild input (R key).
    /// </summary>
    void Update()
    {
        // Press R to rebuild octree (useful for testing or dynamic obstacles)
        if (Input.GetKeyDown(KeyCode.R))
        {
            RebuildOctree();
        }
    }

    /// <summary>
    /// Called in Scene view when Gizmos are enabled.
    /// Draws visualization of octree and navigation graph.
    /// </summary>
    private void OnDrawGizmos()
    {
        // Only draw during play mode when octree exists
        if (!Application.isPlaying) return;
        if (ot == null) return;

        // Draw octree structure
        if (drawOctree && ot.rootNode != null)
        {
            ot.rootNode.Draw();
        }

        // Draw navigation graph
        if (drawGraph && waypoints != null)
        {
            waypoints.Draw();
        }
    }

    // ==========================================
    // PUBLIC METHODS
    // ==========================================

    /// <summary>
    /// Builds the octree and navigation graph from scratch.
    /// Called automatically in Start(), but can be called manually.
    /// 
    /// PROCESS:
    /// 1. Reset ID counter for clean node IDs
    /// 2. Create empty navigation graph
    /// 3. Build octree from world objects
    /// 4. Octree automatically populates the graph with:
    ///    - Nodes (empty cells)
    ///    - Edges (connections between adjacent empty cells)
    /// </summary>
    public void BuildOctree()
    {
        // Validate input
        if (worldObjects == null || worldObjects.Length == 0)
        {
            Debug.LogWarning("CreateOctree: No world objects assigned! Octree will be empty.");
        }

        // Reset ID counter for clean build
        Utils.ResetIds();

        // Create new graph
        waypoints = new Graph();

        // Build octree (this also populates the graph)
        float startTime = Time.realtimeSinceStartup;
        ot = new Octree(worldObjects, nodeMinSize, waypoints);
        float buildTime = Time.realtimeSinceStartup - startTime;

        // Log statistics
        if (logBuildStats)
        {
            Debug.Log($"CreateOctree: Build complete in {buildTime * 1000:F2}ms");
            Debug.Log($"  - Navigable nodes: {waypoints.nodes.Count}");
            Debug.Log($"  - Navigation edges: {waypoints.edges.Count}");
            Debug.Log($"  - Min node size: {nodeMinSize}");
        }
    }

    /// <summary>
    /// Rebuilds the octree. Use this after obstacles have moved.
    /// </summary>
    public void RebuildOctree()
    {
        if (logBuildStats)
        {
            Debug.Log("CreateOctree: Rebuilding octree...");
        }
        BuildOctree();
    }

    /// <summary>
    /// Updates the world objects array and rebuilds.
    /// Use this to add/remove obstacles at runtime.
    /// </summary>
    /// <param name="newWorldObjects">New array of obstacle GameObjects</param>
    public void SetWorldObjects(GameObject[] newWorldObjects)
    {
        worldObjects = newWorldObjects;
        RebuildOctree();
    }

    /// <summary>
    /// Adds a single obstacle and rebuilds the octree.
    /// </summary>
    /// <param name="obstacle">GameObject with Collider to add</param>
    public void AddObstacle(GameObject obstacle)
    {
        if (obstacle == null || obstacle.GetComponent<Collider>() == null)
        {
            Debug.LogError("CreateOctree: Cannot add obstacle without Collider component");
            return;
        }

        // Expand array
        List<GameObject> objects = new List<GameObject>(worldObjects);
        objects.Add(obstacle);
        worldObjects = objects.ToArray();

        RebuildOctree();
    }

    /// <summary>
    /// Removes an obstacle and rebuilds the octree.
    /// </summary>
    /// <param name="obstacle">GameObject to remove</param>
    public void RemoveObstacle(GameObject obstacle)
    {
        List<GameObject> objects = new List<GameObject>(worldObjects);
        objects.Remove(obstacle);
        worldObjects = objects.ToArray();

        RebuildOctree();
    }

    // ==========================================
    // QUERY METHODS
    // ==========================================

    /// <summary>
    /// Checks if a position is in navigable space.
    /// </summary>
    /// <param name="position">World position to check</param>
    /// <returns>True if position is navigable (not inside an obstacle)</returns>
    public bool IsPositionNavigable(Vector3 position)
    {
        if (ot == null) return false;
        return ot.AddDestination(position) != -1;
    }

    /// <summary>
    /// Gets the navigation node at a position.
    /// </summary>
    /// <param name="position">World position</param>
    /// <returns>Node at that position, or null if not navigable</returns>
    public Node GetNodeAtPosition(Vector3 position)
    {
        if (ot == null || waypoints == null) return null;
        
        int nodeId = ot.AddDestination(position);
        if (nodeId == -1) return null;
        
        return waypoints.FindNode(nodeId);
    }

    /// <summary>
    /// Gets the total number of navigable nodes.
    /// </summary>
    public int GetNavigableNodeCount()
    {
        return waypoints?.nodes.Count ?? 0;
    }

    /// <summary>
    /// Gets the total number of navigation edges.
    /// </summary>
    public int GetEdgeCount()
    {
        return waypoints?.edges.Count ?? 0;
    }
}
