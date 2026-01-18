using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// OCTREE - A hierarchical spatial partitioning data structure for 3D space.
/// 
/// PURPOSE:
/// - Divides 3D world into cubic cells (nodes)
/// - Identifies empty/navigable regions vs obstacle-occupied regions
/// - Creates a navigation graph from empty cells for pathfinding
/// 
/// HOW IT WORKS:
/// 1. Start with a bounding box that encompasses all world objects
/// 2. Recursively subdivide into 8 child nodes (octants)
/// 3. Stop subdividing when: node reaches minimum size OR contains no objects
/// 4. Empty leaf nodes become navigation waypoints
/// 5. Adjacent empty nodes are connected to form a navigation graph
/// 
/// VISUAL REPRESENTATION:
///        ┌───────────────────┐
///        │     Root Node     │  (encompasses entire world)
///        └─────────┬─────────┘
///                  │
///     ┌────────────┼────────────┐
///     │            │            │
///  ┌──┴──┐     ┌───┴───┐    ┌───┴───┐
///  │Child│     │ Child │    │ Child │  (8 children per node)
///  │ 0-3 │     │  4-7  │    │  ...  │
///  └──┬──┘     └───────┘    └───────┘
///     │
///  (continue subdividing until minSize or empty)
/// </summary>
public class Octree
{
    // The top-level node containing the entire world
    public OctreeNode rootNode;
    
    // Collection of all empty leaf nodes (navigable spaces)
    public List<OctreeNode> emptyLeaves = new List<OctreeNode>();
    
    // The navigation graph built from empty nodes
    public Graph navigationGraph;

    // OPTIMIZATION: Cache for faster neighbor lookups
    private Dictionary<int, OctreeNode> nodeIdToNode = new Dictionary<int, OctreeNode>();

    /// <summary>
    /// Constructor - Builds the octree and navigation graph.
    /// 
    /// PROCESS:
    /// 1. Calculate world bounds from all objects
    /// 2. Create root node encompassing everything
    /// 3. Insert all objects (triggers recursive subdivision)
    /// 4. Collect empty leaf nodes
    /// 5. Connect adjacent empty nodes to form navigation graph
    /// </summary>
    /// <param name="worldObjects">All collidable objects in the scene</param>
    /// <param name="minNodeSize">Smallest allowed cell size (controls detail level)</param>
    /// <param name="navGraph">Graph to populate with navigation data</param>
    public Octree(GameObject[] worldObjects, float minNodeSize, Graph navGraph)
    {
        navigationGraph = navGraph;
        
        // STEP 1: Calculate bounding box that contains all world objects
        Bounds bounds = CalculateWorldBounds(worldObjects);
        
        // STEP 2: Make the bounds cubic (same size in all dimensions)
        // This ensures uniform octree subdivision
        bounds = MakeCubicBounds(bounds);
        
        // STEP 3: Create root node
        rootNode = new OctreeNode(bounds, minNodeSize, null);
        
        // STEP 4: Insert all objects into octree
        AddObjects(worldObjects);
        
        // STEP 5: Collect empty leaves and build navigation graph
        CollectEmptyLeaves(rootNode);
        
        // STEP 6: Connect neighboring empty nodes
        ConnectNeighbors();
        
        Debug.Log($"Octree built: {emptyLeaves.Count} navigable nodes, {navigationGraph.edges.Count} connections");
    }

    /// <summary>
    /// Calculates a bounding box that encompasses all world objects.
    /// </summary>
    private Bounds CalculateWorldBounds(GameObject[] worldObjects)
    {
        if (worldObjects == null || worldObjects.Length == 0)
        {
            return new Bounds(Vector3.zero, Vector3.one * 10f);
        }

        Bounds bounds = new Bounds();
        foreach (GameObject go in worldObjects)
        {
            Collider collider = go.GetComponent<Collider>();
            if (collider != null)
            {
                bounds.Encapsulate(collider.bounds);
            }
        }
        return bounds;
    }

    /// <summary>
    /// Converts bounds to a cube (equal dimensions on all axes).
    /// Adds padding to ensure objects don't touch boundaries.
    /// </summary>
    private Bounds MakeCubicBounds(Bounds bounds)
    {
        float maxSize = Mathf.Max(bounds.size.x, bounds.size.y, bounds.size.z);
        Vector3 sizeVector = new Vector3(maxSize, maxSize, maxSize) * 1.1f; // 10% padding
        bounds.SetMinMax(bounds.center - sizeVector, bounds.center + sizeVector);
        return bounds;
    }

    /// <summary>
    /// Inserts all world objects into the octree.
    /// Each object triggers subdivision of nodes it intersects.
    /// </summary>
    public void AddObjects(GameObject[] worldObjects)
    {
        foreach (GameObject go in worldObjects)
        {
            if (go != null && go.GetComponent<Collider>() != null)
            {
                rootNode.AddObject(go);
            }
        }
    }

    /// <summary>
    /// Finds which octree node contains a given position.
    /// Used to determine start/end nodes for pathfinding.
    /// 
    /// RETURNS: Node ID if position is in navigable space, -1 otherwise
    /// </summary>
    public int FindContainingNode(Vector3 position)
    {
        return FindContainingNodeRecursive(rootNode, position);
    }

    private int FindContainingNodeRecursive(OctreeNode node, Vector3 position)
    {
        if (node == null) return -1;

        // Leaf node - check if it contains the position and is empty
        if (node.children == null)
        {
            if (node.nodeBounds.Contains(position) && node.IsEmpty)
            {
                return node.id;
            }
            return -1;
        }

        // Internal node - search children
        foreach (OctreeNode child in node.children)
        {
            if (child != null && child.nodeBounds.Contains(position))
            {
                int result = FindContainingNodeRecursive(child, position);
                if (result != -1) return result;
            }
        }
        return -1;
    }

    /// <summary>
    /// Alias for FindContainingNode - used when setting pathfinding destination.
    /// </summary>
    public int AddDestination(Vector3 destination)
    {
        return FindContainingNode(destination);
    }

    /// <summary>
    /// Recursively collects all empty leaf nodes.
    /// These become the waypoints in the navigation graph.
    /// 
    /// A node is added to navigation if:
    /// - It's a leaf (no children)
    /// - It contains no obstacles
    /// </summary>
    private void CollectEmptyLeaves(OctreeNode node)
    {
        if (node == null) return;

        if (node.children == null) // Leaf node
        {
            if (node.IsEmpty)
            {
                emptyLeaves.Add(node);
                nodeIdToNode[node.id] = node; // Cache for fast lookup
                navigationGraph.AddNode(node);
            }
        }
        else // Internal node - recurse into children
        {
            foreach (OctreeNode child in node.children)
            {
                CollectEmptyLeaves(child);
            }
        }
    }

    /// <summary>
    /// OPTIMIZED: Connects adjacent empty nodes to form navigation graph.
    /// 
    /// OPTIMIZATION IMPROVEMENTS:
    /// 1. Uses spatial hashing instead of O(n²) comparison
    /// 2. Only checks 6 face-adjacent directions (not all pairs)
    /// 3. Uses bounds intersection for accurate adjacency detection
    /// 
    /// ADJACENCY: Two nodes are neighbors if they share a face (touch each other)
    /// 
    ///     ┌───┐
    ///     │ B │  ← B is above A (shares top face)
    ///     ├───┤
    ///     │ A │
    ///     └───┘
    /// </summary>
    private void ConnectNeighbors()
    {
        // 6 cardinal directions for face-adjacent neighbors
        Vector3[] directions = new Vector3[]
        {
            Vector3.right,    // +X
            Vector3.left,     // -X
            Vector3.up,       // +Y
            Vector3.down,     // -Y
            Vector3.forward,  // +Z
            Vector3.back      // -Z
        };

        float epsilon = 0.01f; // Small tolerance for floating point comparison

        // OPTIMIZATION: Build spatial hash for O(1) neighbor lookup
        Dictionary<Vector3Int, List<OctreeNode>> spatialHash = BuildSpatialHash();

        foreach (OctreeNode node in emptyLeaves)
        {
            Vector3 center = node.nodeBounds.center;
            float halfSize = node.nodeBounds.extents.y;

            foreach (Vector3 dir in directions)
            {
                // Calculate the center of a potential neighbor in this direction
                Vector3 neighborCenter = center + dir * (halfSize * 2);
                
                // Find nodes near this position
                List<OctreeNode> candidates = GetCandidatesFromHash(spatialHash, neighborCenter, halfSize);

                foreach (OctreeNode candidate in candidates)
                {
                    if (candidate.id == node.id) continue;

                    // Check if they actually share a face
                    if (AreNodesAdjacent(node, candidate, epsilon))
                    {
                        navigationGraph.AddEdge(node, candidate);
                    }
                }
            }
        }
    }

    /// <summary>
    /// Builds a spatial hash map for efficient neighbor queries.
    /// Divides space into grid cells and maps nodes to cells they occupy.
    /// </summary>
    private Dictionary<Vector3Int, List<OctreeNode>> BuildSpatialHash()
    {
        Dictionary<Vector3Int, List<OctreeNode>> hash = new Dictionary<Vector3Int, List<OctreeNode>>();
        float cellSize = 10f; // Adjust based on your world scale

        foreach (OctreeNode node in emptyLeaves)
        {
            Vector3Int key = GetHashKey(node.nodeBounds.center, cellSize);
            
            if (!hash.ContainsKey(key))
            {
                hash[key] = new List<OctreeNode>();
            }
            hash[key].Add(node);
        }

        return hash;
    }

    private Vector3Int GetHashKey(Vector3 position, float cellSize)
    {
        return new Vector3Int(
            Mathf.FloorToInt(position.x / cellSize),
            Mathf.FloorToInt(position.y / cellSize),
            Mathf.FloorToInt(position.z / cellSize)
        );
    }

    private List<OctreeNode> GetCandidatesFromHash(
        Dictionary<Vector3Int, List<OctreeNode>> hash, 
        Vector3 position, 
        float searchRadius)
    {
        List<OctreeNode> candidates = new List<OctreeNode>();
        float cellSize = 10f;

        // Check neighboring hash cells
        for (int dx = -1; dx <= 1; dx++)
        {
            for (int dy = -1; dy <= 1; dy++)
            {
                for (int dz = -1; dz <= 1; dz++)
                {
                    Vector3Int key = GetHashKey(position, cellSize);
                    key.x += dx;
                    key.y += dy;
                    key.z += dz;

                    if (hash.TryGetValue(key, out List<OctreeNode> nodes))
                    {
                        candidates.AddRange(nodes);
                    }
                }
            }
        }

        return candidates;
    }

    /// <summary>
    /// Determines if two nodes share a face (are truly adjacent).
    /// Uses bounds expansion with small epsilon for tolerance.
    /// </summary>
    private bool AreNodesAdjacent(OctreeNode a, OctreeNode b, float epsilon)
    {
        // Expand bounds slightly and check intersection
        Bounds expandedA = a.nodeBounds;
        expandedA.Expand(epsilon * 2);

        if (!expandedA.Intersects(b.nodeBounds)) return false;

        // Additional check: centers should be aligned on at least 2 axes
        Vector3 diff = b.nodeBounds.center - a.nodeBounds.center;
        float expectedDistance = a.nodeBounds.extents.y + b.nodeBounds.extents.y;

        int alignedAxes = 0;
        if (Mathf.Abs(diff.x) < a.nodeBounds.extents.x + epsilon) alignedAxes++;
        if (Mathf.Abs(diff.y) < a.nodeBounds.extents.y + epsilon) alignedAxes++;
        if (Mathf.Abs(diff.z) < a.nodeBounds.extents.z + epsilon) alignedAxes++;

        return alignedAxes >= 2;
    }
}
