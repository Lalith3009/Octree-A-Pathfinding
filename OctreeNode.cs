using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Represents a single object stored in the octree.
/// Contains the object's bounding box for intersection tests.
/// </summary>
public struct OctreeObject
{
    public Bounds bounds;
    public GameObject gameObject;

    public OctreeObject(GameObject go)
    {
        bounds = go.GetComponent<Collider>().bounds;
        gameObject = go;
    }
}

/// <summary>
/// OCTREE NODE - A single cubic cell in the octree hierarchy.
/// 
/// STRUCTURE:
/// Each node can be either:
/// - LEAF: Has no children, may contain objects
/// - INTERNAL: Has 8 children, objects distributed among them
/// 
/// CHILD LAYOUT (indices 0-7):
///        TOP LAYER (y+)           BOTTOM LAYER (y-)
///       ┌─────┬─────┐            ┌─────┬─────┐
///       │  2  │  3  │            │  6  │  7  │
///       │(-,+)│(+,+)│            │(-,-)│(+,-)│
///       ├─────┼─────┤            ├─────┼─────┤
///       │  0  │  1  │            │  4  │  5  │
///       │(-,-)│(+,-)│            │(-,-)│(+,-)│
///       └─────┴─────┘            └─────┴─────┘
///       z- front                 z- front
/// 
/// Index mapping:
///   0: (-x, +y, -z)  top-front-left
///   1: (+x, +y, -z)  top-front-right
///   2: (-x, +y, +z)  top-back-left
///   3: (+x, +y, +z)  top-back-right
///   4: (-x, -y, -z)  bottom-front-left
///   5: (+x, -y, -z)  bottom-front-right
///   6: (-x, -y, +z)  bottom-back-left
///   7: (+x, -y, +z)  bottom-back-right
/// </summary>
public class OctreeNode
{
    // Unique identifier for this node
    public int id;
    
    // The 3D region this node represents
    public Bounds nodeBounds;
    
    // Pre-calculated bounds for potential children
    private Bounds[] childBounds;
    
    // Child nodes (null if leaf)
    public OctreeNode[] children = null;
    
    // Minimum allowed node size (controls subdivision depth)
    private float minSize;
    
    // Objects contained directly in this node
    public List<OctreeObject> containedObjects = new List<OctreeObject>();
    
    // Parent node (null for root)
    public OctreeNode parent;

    /// <summary>
    /// Property to check if this node is empty (navigable)
    /// </summary>
    public bool IsEmpty => containedObjects.Count == 0;

    /// <summary>
    /// Property to check if this is a leaf node
    /// </summary>
    public bool IsLeaf => children == null;

    /// <summary>
    /// Constructor - Creates a new octree node.
    /// Pre-calculates child bounds for efficient subdivision.
    /// </summary>
    /// <param name="b">Bounding box for this node</param>
    /// <param name="minNodeSize">Minimum size before stopping subdivision</param>
    /// <param name="p">Parent node (null for root)</param>
    public OctreeNode(Bounds b, float minNodeSize, OctreeNode p)
    {
        nodeBounds = b;
        minSize = minNodeSize;
        id = Utils.id_number++;
        parent = p;

        // Pre-calculate child bounds
        // This is done once at construction for efficiency
        CalculateChildBounds();
    }

    /// <summary>
    /// Pre-calculates the 8 child bounds.
    /// 
    /// MATH:
    /// - Each child is 1/2 the size of parent
    /// - Child centers are offset by 1/4 parent size in each direction
    /// 
    /// EXAMPLE (2D view, showing 4 of 8 children):
    ///     Parent (size = 8)
    ///     ┌───────────────┐
    ///     │ ┌───┐   ┌───┐ │
    ///     │ │ 0 │   │ 1 │ │  children at y+
    ///     │ └───┘   └───┘ │
    ///     │ ┌───┐   ┌───┐ │
    ///     │ │ 4 │   │ 5 │ │  children at y-
    ///     │ └───┘   └───┘ │
    ///     └───────────────┘
    /// </summary>
    private void CalculateChildBounds()
    {
        float quarter = nodeBounds.size.y / 4.0f;
        float childLength = nodeBounds.size.y / 2;
        Vector3 childSize = new Vector3(childLength, childLength, childLength);

        childBounds = new Bounds[8];
        
        // Top layer (y+)
        childBounds[0] = new Bounds(nodeBounds.center + new Vector3(-quarter,  quarter, -quarter), childSize);
        childBounds[1] = new Bounds(nodeBounds.center + new Vector3( quarter,  quarter, -quarter), childSize);
        childBounds[2] = new Bounds(nodeBounds.center + new Vector3(-quarter,  quarter,  quarter), childSize);
        childBounds[3] = new Bounds(nodeBounds.center + new Vector3( quarter,  quarter,  quarter), childSize);
        
        // Bottom layer (y-)
        childBounds[4] = new Bounds(nodeBounds.center + new Vector3(-quarter, -quarter, -quarter), childSize);
        childBounds[5] = new Bounds(nodeBounds.center + new Vector3( quarter, -quarter, -quarter), childSize);
        childBounds[6] = new Bounds(nodeBounds.center + new Vector3(-quarter, -quarter,  quarter), childSize);
        childBounds[7] = new Bounds(nodeBounds.center + new Vector3( quarter, -quarter,  quarter), childSize);
    }

    /// <summary>
    /// Adds an object to the octree.
    /// Entry point that delegates to DivideAndAdd.
    /// </summary>
    public void AddObject(GameObject go)
    {
        DivideAndAdd(go);
    }

    /// <summary>
    /// Core insertion algorithm - recursively subdivides and places object.
    /// 
    /// ALGORITHM:
    /// 1. If we've reached minimum size → store object here, stop
    /// 2. Create children if they don't exist
    /// 3. Check which children the object intersects
    /// 4. If object intersects any child → recurse into those children
    /// 5. If object doesn't fit in any child → store in this node
    /// 
    /// VISUAL EXAMPLE:
    /// 
    /// Object spans children 0 and 1:
    /// ┌───────────────┐
    /// │ ┌───────────┐ │
    /// │ │  Object   │ │ ← Object stored in BOTH child 0 AND child 1
    /// │ └───────────┘ │
    /// │ ┌───┐   ┌───┐ │
    /// │ │   │   │   │ │
    /// │ └───┘   └───┘ │
    /// └───────────────┘
    /// 
    /// Result: Object causes subdivision, marked in both intersecting children
    /// </summary>
    public void DivideAndAdd(GameObject go)
    {
        OctreeObject octObj = new OctreeObject(go);

        // BASE CASE: Reached minimum subdivision level
        // Store object here regardless of fit
        if (nodeBounds.size.y <= minSize)
        {
            containedObjects.Add(octObj);
            return;
        }

        // Ensure children exist
        if (children == null)
        {
            children = new OctreeNode[8];
        }

        // Track if object was placed in any child
        bool placedInChild = false;

        // Check each potential child
        for (int i = 0; i < 8; i++)
        {
            // Lazy initialization of children
            if (children[i] == null)
            {
                children[i] = new OctreeNode(childBounds[i], minSize, this);
            }

            // If object intersects this child's bounds, recurse
            if (childBounds[i].Intersects(octObj.bounds))
            {
                placedInChild = true;
                children[i].DivideAndAdd(go);
            }
        }

        // EDGE CASE: Object doesn't intersect any child
        // (shouldn't happen with correct bounds, but handle gracefully)
        if (!placedInChild)
        {
            containedObjects.Add(octObj);
            children = null; // Revert to leaf
        }
    }

    /// <summary>
    /// Debug visualization using Unity Gizmos.
    /// 
    /// COLOR CODING:
    /// - GREEN wireframe: Node boundaries
    /// - RED solid: Objects/obstacles
    /// - BLUE transparent: Occupied nodes (contain objects)
    /// </summary>
    public void Draw()
    {
        // Draw this node's boundary
        Gizmos.color = new Color(0.0f, 1.0f, 0.0f); // Green
        Gizmos.DrawWireCube(nodeBounds.center, nodeBounds.size);

        // Draw contained objects
        Gizmos.color = new Color(1.0f, 0.0f, 0.0f); // Red
        foreach (OctreeObject obj in containedObjects)
        {
            Gizmos.DrawCube(obj.bounds.center, obj.bounds.size + new Vector3(0.1f, 0.1f, 0.1f));
        }

        // Recurse into children
        if (children != null)
        {
            for (int i = 0; i < 8; i++)
            {
                if (children[i] != null)
                {
                    children[i].Draw();
                }
            }
        }
        // Highlight occupied leaf nodes
        else if (containedObjects.Count != 0)
        {
            Gizmos.color = new Color(0.0f, 0.0f, 1.0f, 0.25f); // Semi-transparent blue
            Gizmos.DrawCube(nodeBounds.center, nodeBounds.size);
        }
    }
}
