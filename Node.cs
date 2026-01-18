using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// EDGE - A connection between two nodes in the navigation graph.
/// 
/// Represents a traversable path from one navigable region to another.
/// Edges are created bidirectionally (A→B and B→A are separate edges).
/// 
/// STRUCTURE:
///     ┌──────────┐         ┌──────────┐
///     │  Node A  │ ──────▶ │  Node B  │
///     │ (start)  │  Edge   │  (end)   │
///     └──────────┘         └──────────┘
/// </summary>
public class Edge
{
    // The node this edge originates from
    public Node startNode;
    
    // The node this edge leads to
    public Node endNode;

    /// <summary>
    /// Creates a directed edge from one node to another.
    /// </summary>
    /// <param name="from">Source node</param>
    /// <param name="to">Destination node</param>
    public Edge(Node from, Node to)
    {
        startNode = from;
        endNode = to;
    }

    /// <summary>
    /// Calculates the cost (length) of traversing this edge.
    /// Uses squared distance for efficiency.
    /// </summary>
    public float GetCost()
    {
        return Vector3.SqrMagnitude(
            startNode.octreeNode.nodeBounds.center - 
            endNode.octreeNode.nodeBounds.center
        );
    }
}

/// <summary>
/// NODE - A vertex in the navigation graph, representing a navigable position.
/// 
/// Each Node wraps an OctreeNode (empty cell) and adds:
/// - Connections to neighboring nodes (edges)
/// - Pathfinding state (g, h, f costs, came-from pointer)
/// 
/// RELATIONSHIP:
/// ┌────────────────────────────────────────────┐
/// │           Graph Node                       │
/// │  ┌─────────────────────────────────────┐   │
/// │  │         OctreeNode                  │   │
/// │  │  (physical 3D space information)   │   │
/// │  └─────────────────────────────────────┘   │
/// │                                            │
/// │  + edgeList (connections)                  │
/// │  + g, h, f (pathfinding costs)             │
/// │  + cameFrom (path reconstruction)          │
/// └────────────────────────────────────────────┘
/// 
/// A* COST TERMINOLOGY:
/// - g: Cost from START to this node (actual, known)
/// - h: Cost from this node to GOAL (estimated, heuristic)
/// - f: Total estimated cost (f = g + h)
/// 
/// EXAMPLE:
///   START ────○────○──── GOAL
///          g=10  g=20
///               h=15
///               f=35
/// </summary>
public class Node
{
    // Connections to other nodes (outgoing edges)
    public List<Edge> edgeList = new List<Edge>();
    
    // Deprecated - use edgeList instead
    [System.Obsolete("Use edgeList for path storage")]
    public Node path = null;

    // The OctreeNode this graph node represents
    public OctreeNode octreeNode;

    // ============================================
    // A* PATHFINDING STATE
    // These values are updated during pathfinding
    // ============================================
    
    /// <summary>
    /// g-score: Actual cost from start node to this node.
    /// Updated when a shorter path is found.
    /// </summary>
    public float g;
    
    /// <summary>
    /// h-score: Heuristic estimate from this node to goal.
    /// Calculated once when node is discovered.
    /// </summary>
    public float h;
    
    /// <summary>
    /// f-score: Total estimated cost (f = g + h).
    /// Used to prioritize which node to explore next.
    /// </summary>
    public float f;
    
    /// <summary>
    /// Pointer to the previous node in the optimal path.
    /// Used to reconstruct the path after A* completes.
    /// 
    /// EXAMPLE:
    ///   A.cameFrom = null  (start)
    ///   B.cameFrom = A
    ///   C.cameFrom = B
    ///   D.cameFrom = C     (goal)
    ///   
    ///   Path: A → B → C → D
    /// </summary>
    public Node cameFrom;

    /// <summary>
    /// Creates a new graph node wrapping an OctreeNode.
    /// </summary>
    /// <param name="n">The OctreeNode to wrap</param>
    public Node(OctreeNode n)
    {
        octreeNode = n;
        cameFrom = null;
        g = float.MaxValue;
        h = 0;
        f = float.MaxValue;
    }

    /// <summary>
    /// Gets the wrapped OctreeNode.
    /// </summary>
    public OctreeNode GetNode()
    {
        return octreeNode;
    }

    /// <summary>
    /// Gets the unique ID of this node (from wrapped OctreeNode).
    /// </summary>
    public int GetId()
    {
        return octreeNode.id;
    }

    /// <summary>
    /// Gets the world position of this node's center.
    /// </summary>
    public Vector3 GetPosition()
    {
        return octreeNode.nodeBounds.center;
    }
}
