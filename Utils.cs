using UnityEngine;

/// <summary>
/// UTILS - Global utilities for the octree pathfinding system.
/// 
/// Contains:
/// - Unique ID generation for octree nodes
/// - Helper methods shared across classes
/// </summary>
public class Utils
{
    /// <summary>
    /// Global counter for generating unique node IDs.
    /// Each OctreeNode gets a unique ID when created.
    /// 
    /// USAGE:
    /// int myId = Utils.id_number++;  // Get ID and increment
    /// </summary>
    public static int id_number = 0;

    /// <summary>
    /// Resets the ID counter to 0.
    /// Call this before building a new octree to ensure clean IDs.
    /// 
    /// WHY NEEDED:
    /// Without reset, IDs keep incrementing across rebuilds,
    /// which can cause issues with dictionary lookups.
    /// </summary>
    public static void ResetIds()
    {
        id_number = 0;
    }
}

// NOTE: CreateOctree and FlyTo are in their own separate files:
// - CreateOctree.cs
// - FlyTo.cs
