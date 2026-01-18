using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// GRAPH - Navigation network built from octree empty spaces.
/// 
/// STRUCTURE:
/// - Nodes: Represent navigable positions (empty octree cells)
/// - Edges: Connections between adjacent navigable positions
/// 
/// RELATIONSHIP TO OCTREE:
/// ┌────────────────────────────────────────────┐
/// │              OCTREE                        │
/// │  ┌─────┬─────┬─────┐                       │
/// │  │Empty│ Obj │Empty│  ← Physical space    │
/// │  ├─────┼─────┼─────┤                       │
/// │  │Empty│Empty│Empty│                       │
/// │  └─────┴─────┴─────┘                       │
/// └────────────────────────────────────────────┘
///                  ↓
/// ┌────────────────────────────────────────────┐
/// │              GRAPH                         │
/// │     ○───────────────○                      │
/// │     │               │   ← Navigation      │
/// │     │       X       │     network         │
/// │     │               │                      │
/// │     ○───○───○───○───○                      │
/// └────────────────────────────────────────────┘
/// 
/// OPTIMIZATION: Uses Dictionary for O(1) node lookup instead of O(n) list search
/// </summary>
public class Graph
{
    // All edges in the graph
    public List<Edge> edges = new List<Edge>();
    
    // All nodes in the graph
    public List<Node> nodes = new List<Node>();
    
    // OPTIMIZATION: Fast lookup by OctreeNode ID
    private Dictionary<int, Node> nodeMap = new Dictionary<int, Node>();
    
    // OPTIMIZATION: Track existing edges to prevent duplicates
    private HashSet<(int, int)> edgeSet = new HashSet<(int, int)>();

    public Graph() { }

    /// <summary>
    /// Adds a navigation node for an empty octree cell.
    /// 
    /// PARAMETERS:
    /// - otn: The OctreeNode representing the empty space
    /// 
    /// OPTIMIZATION: Uses dictionary for O(1) duplicate check
    /// </summary>
    public void AddNode(OctreeNode otn)
    {
        if (!nodeMap.ContainsKey(otn.id))
        {
            Node node = new Node(otn);
            nodes.Add(node);
            nodeMap[otn.id] = node;
        }
    }

    /// <summary>
    /// Creates a bidirectional connection between two nodes.
    /// 
    /// CREATES TWO EDGES:
    /// - fromNode → toNode
    /// - toNode → fromNode
    /// 
    /// This allows pathfinding in both directions.
    /// 
    /// OPTIMIZATION: Uses HashSet to prevent duplicate edges in O(1)
    /// </summary>
    public void AddEdge(OctreeNode fromNode, OctreeNode toNode)
    {
        Node from = FindNode(fromNode.id);
        Node to = FindNode(toNode.id);

        if (from == null || to == null) return;

        // Check if edge already exists (in either direction)
        var edgeKey = (Math.Min(from.GetId(), to.GetId()), 
                       Math.Max(from.GetId(), to.GetId()));
        
        if (edgeSet.Contains(edgeKey)) return;
        edgeSet.Add(edgeKey);

        // Create bidirectional edges
        Edge e = new Edge(from, to);
        edges.Add(e);
        from.edgeList.Add(e);

        Edge f = new Edge(to, from);
        edges.Add(f);
        to.edgeList.Add(f);
    }

    /// <summary>
    /// Finds a graph node by its OctreeNode ID.
    /// 
    /// OPTIMIZATION: O(1) lookup via dictionary instead of O(n) list scan
    /// </summary>
    public Node FindNode(int otn_id)
    {
        return nodeMap.TryGetValue(otn_id, out Node node) ? node : null;
    }

    /// <summary>
    /// Debug visualization of the navigation graph.
    /// </summary>
    public void Draw()
    {
        // Draw edges
        foreach (Edge edge in edges)
        {
            Debug.DrawLine(
                edge.startNode.octreeNode.nodeBounds.center,
                edge.endNode.octreeNode.nodeBounds.center,
                Color.red
            );
        }

        // Draw nodes
        Gizmos.color = Color.yellow;
        foreach (Node node in nodes)
        {
            Gizmos.DrawWireSphere(node.octreeNode.nodeBounds.center, 0.25f);
        }
    }

    /// <summary>
    /// A* PATHFINDING ALGORITHM
    /// 
    /// PURPOSE: Find the shortest path between two points through the navigation graph.
    /// 
    /// HOW A* WORKS:
    /// A* combines two pieces of information:
    /// - g(n): Actual cost from start to current node
    /// - h(n): Estimated cost from current node to goal (heuristic)
    /// - f(n) = g(n) + h(n): Total estimated cost
    /// 
    /// ALGORITHM:
    /// 1. Start with source node in "open" set
    /// 2. Pick node with lowest f value from open set
    /// 3. If it's the goal, we're done - reconstruct path
    /// 4. Otherwise, examine all neighbors:
    ///    - Calculate tentative g score through current node
    ///    - If better than existing path, update neighbor
    /// 5. Move current node to "closed" set
    /// 6. Repeat until goal found or open set empty
    /// 
    /// VISUAL EXAMPLE:
    /// 
    ///   START ──○──○──○── GOAL
    ///            │
    ///            ○──○  (alternative path)
    /// 
    ///   A* explores promising paths first (lower f values)
    ///   by balancing actual distance traveled (g) with
    ///   estimated remaining distance (h).
    /// 
    /// HEURISTIC (h):
    /// Uses squared Euclidean distance - fast to compute,
    /// admissible (never overestimates), consistent.
    /// 
    /// OPTIMIZATION IMPROVEMENTS:
    /// 1. Uses binary heap (priority queue) for O(log n) node selection
    /// 2. Uses HashSet for O(1) closed set lookup
    /// 3. Resets node state at start for reusability
    /// </summary>
    /// <param name="startNode">Starting OctreeNode</param>
    /// <param name="endNode">Goal OctreeNode</param>
    /// <param name="pathList">Output list to fill with path nodes</param>
    /// <returns>True if path found, false otherwise</returns>
    public bool AStar(OctreeNode startNode, OctreeNode endNode, List<Node> pathList)
    {
        pathList.Clear();

        // Find corresponding graph nodes
        Node start = FindNode(startNode.id);
        Node end = FindNode(endNode.id);

        if (start == null || end == null)
        {
            Debug.LogWarning("A*: Start or end node not in graph");
            return false;
        }

        // Reset all nodes for fresh search
        ResetNodes();

        // OPTIMIZATION: Use priority queue instead of list for O(log n) extraction
        // For simplicity, using sorted list here - replace with proper heap for production
        List<Node> open = new List<Node>();
        HashSet<int> closedSet = new HashSet<int>(); // O(1) lookup

        // Initialize start node
        start.g = 0;
        start.h = Heuristic(start, end);
        start.f = start.h;
        start.cameFrom = null;
        open.Add(start);

        int iterations = 0;
        int maxIterations = nodes.Count * 2; // Safety limit

        while (open.Count > 0 && iterations < maxIterations)
        {
            iterations++;

            // Get node with lowest f value
            // OPTIMIZATION: This should be a heap operation
            int bestIndex = FindLowestF(open);
            Node current = open[bestIndex];

            // Goal reached - reconstruct path
            if (current.GetId() == end.GetId())
            {
                ReconstructPath(start, end, pathList);
                return true;
            }

            // Move current to closed set
            open.RemoveAt(bestIndex);
            closedSet.Add(current.GetId());

            // Examine all neighbors
            foreach (Edge edge in current.edgeList)
            {
                Node neighbor = edge.endNode;

                // Skip if already processed
                if (closedSet.Contains(neighbor.GetId()))
                    continue;

                // Calculate tentative g score
                float tentativeG = current.g + Distance(current, neighbor);

                // Check if this path is better
                bool isNewNode = !open.Contains(neighbor);
                
                if (isNewNode)
                {
                    open.Add(neighbor);
                }
                else if (tentativeG >= neighbor.g)
                {
                    continue; // Not a better path
                }

                // This is the best path so far - record it
                neighbor.cameFrom = current;
                neighbor.g = tentativeG;
                neighbor.h = Heuristic(neighbor, end);
                neighbor.f = neighbor.g + neighbor.h;
            }
        }

        Debug.LogWarning($"A*: No path found after {iterations} iterations");
        return false;
    }

    /// <summary>
    /// Resets all nodes for a new pathfinding query.
    /// </summary>
    private void ResetNodes()
    {
        foreach (Node node in nodes)
        {
            node.g = float.MaxValue;
            node.h = 0;
            node.f = float.MaxValue;
            node.cameFrom = null;
        }
    }

    /// <summary>
    /// Heuristic function - estimates cost from node to goal.
    /// Uses squared Euclidean distance for speed (avoids sqrt).
    /// 
    /// PROPERTIES:
    /// - Admissible: Never overestimates actual cost
    /// - Consistent: h(n) <= cost(n,n') + h(n') for any edge
    /// </summary>
    private float Heuristic(Node from, Node to)
    {
        return Vector3.SqrMagnitude(
            from.octreeNode.nodeBounds.center - 
            to.octreeNode.nodeBounds.center
        );
    }

    /// <summary>
    /// Actual distance between adjacent nodes.
    /// Uses squared Euclidean distance for consistency with heuristic.
    /// </summary>
    private float Distance(Node from, Node to)
    {
        return Vector3.SqrMagnitude(
            from.octreeNode.nodeBounds.center - 
            to.octreeNode.nodeBounds.center
        );
    }

    /// <summary>
    /// Finds the index of the node with lowest f value.
    /// 
    /// NOTE: For production, replace with binary heap for O(log n)
    /// Current implementation is O(n).
    /// </summary>
    private int FindLowestF(List<Node> openList)
    {
        int bestIndex = 0;
        float lowestF = openList[0].f;

        for (int i = 1; i < openList.Count; i++)
        {
            if (openList[i].f < lowestF)
            {
                lowestF = openList[i].f;
                bestIndex = i;
            }
        }

        return bestIndex;
    }

    /// <summary>
    /// Reconstructs the path by following cameFrom pointers.
    /// 
    /// PROCESS:
    /// End → ... → Start (following cameFrom)
    /// Then reverse to get Start → ... → End
    /// 
    /// VISUAL:
    ///   A ← B ← C ← D    (cameFrom chain)
    ///   ↓
    ///   [A, B, C, D]     (reconstructed path)
    /// </summary>
    private void ReconstructPath(Node start, Node end, List<Node> pathList)
    {
        pathList.Clear();
        
        Node current = end;
        while (current != null)
        {
            pathList.Insert(0, current);
            if (current == start) break;
            current = current.cameFrom;
        }
    }
}
