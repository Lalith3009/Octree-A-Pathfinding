# Octree-Based 3D Pathfinding System

For our Algorithm Design and Analysis class, my group member and I developed a complete 3D pathfinding system using an Octree spatial partitioning data structure combined with the A* search algorithm. The Octree recursively subdivides 3D space into eight octants, efficiently identifying navigable regions by distinguishing empty cells from those containing obstacles. Empty leaf nodes are then connected to form a navigation graph, where adjacent cells become linked waypoints. We implemented the A* algorithm to find optimal paths through this graph, using the f(n) = g(n) + h(n) cost function, where g(n) represents the actual distance traveled from the start and h(n) is a heuristic estimate (squared Euclidean distance) to the goal. Our implementation includes several optimizations such as dictionary-based O(1) node lookups, HashSet duplicate edge prevention, and spatial hashing for efficient neighbor detection. The system was built in Unity using C# and enables autonomous agents to navigate complex 3D environments by computing waypoint sequences that avoid obstacles while minimizing travel distance.

---

## Table of Contents

1. [System Overview](#system-overview)
2. [Architecture](#architecture)
3. [Component Details](#component-details)
4. [Algorithm Explanations](#algorithm-explanations)
5. [File Structure](#file-structure)
6. [Unity Setup Guide](#unity-setup-guide)

---

## System Overview

This is a **complete implementation** of 3D pathfinding using:
- **Octree**: Spatial partitioning of 3D space
- **Navigation Graph**: Network of traversable positions
- **A* Algorithm**: Optimal path computation

### What Each Part Does

```
┌─────────────────────────────────────────────────────────────────────────┐
│                         PATHFINDING PIPELINE                            │
├─────────────────────────────────────────────────────────────────────────┤
│                                                                         │
│   WORLD OBJECTS              OCTREE                  NAVIGATION         │
│   ┌───────────┐         ┌─────────────┐           ┌─────────────┐       │
│   │ Obstacles │   ───▶  │ Subdivide   │   ───▶    │ Empty cells │       │
│   │ Colliders │         │ space       │           │ become      │       │
│   └───────────┘         │ recursively │           │ waypoints   │       │
│                         └─────────────┘           └─────────────┘       │
│                                                          │              │
│                                                          ▼              │
│   PATH RESULT               A*                    GRAPH                 │
│   ┌───────────┐         ┌─────────────┐         ┌─────────────┐        │
│   │ Waypoint  │   ◀───  │ Find best   │   ◀───  │ Connect     │        │
│   │ sequence  │         │ path        │         │ adjacent    │        │
│   └───────────┘         └─────────────┘         │ waypoints   │        │
│                                                 └─────────────┘        │
│                                                                         │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## Architecture

### Class Diagram

```
┌─────────────────┐     contains      ┌─────────────────┐
│    Octree       │◆────────────────▶│   OctreeNode    │
├─────────────────┤                   ├─────────────────┤
│ - rootNode      │                   │ - id            │
│ - emptyLeaves   │                   │ - nodeBounds    │
│ - navGraph      │                   │ - children[8]   │
├─────────────────┤                   │ - containedObjs │
│ + AddObjects()  │                   ├─────────────────┤
│ + FindNode()    │                   │ + AddObject()   │
│ + Connect()     │                   │ + DivideAndAdd()│
└─────────────────┘                   └─────────────────┘
        │                                     │
        │ builds                              │ wraps
        ▼                                     ▼
┌─────────────────┐     contains      ┌─────────────────┐
│     Graph       │◆────────────────▶│      Node       │
├─────────────────┤                   ├─────────────────┤
│ - nodes[]       │                   │ - octreeNode    │
│ - edges[]       │                   │ - edgeList[]    │
│ - nodeMap       │                   │ - g, h, f       │
├─────────────────┤                   │ - cameFrom      │
│ + AddNode()     │                   ├─────────────────┤
│ + AddEdge()     │                   │ + GetPosition() │
│ + AStar()       │                   └─────────────────┘
└─────────────────┘
        │
        │ contains
        ▼
┌─────────────────┐
│      Edge       │
├─────────────────┤
│ - startNode     │
│ - endNode       │
├─────────────────┤
│ + GetCost()     │
└─────────────────┘
```

### Data Flow

```
1. CONSTRUCTION PHASE
   ┌──────────────────────────────────────────────────────────────┐
   │ WorldObjects[] ──▶ Octree.AddObjects() ──▶ OctreeNode tree  │
   │                                                              │
   │ Empty OctreeNodes ──▶ Graph.AddNode() ──▶ Node list         │
   │                                                              │
   │ Adjacent Nodes ──▶ Graph.AddEdge() ──▶ Edge connections     │
   └──────────────────────────────────────────────────────────────┘

2. PATHFINDING PHASE
   ┌──────────────────────────────────────────────────────────────┐
   │ Start Position ──▶ Octree.FindNode() ──▶ Start Node         │
   │ Goal Position  ──▶ Octree.FindNode() ──▶ Goal Node          │
   │                                                              │
   │ (Start, Goal) ──▶ Graph.AStar() ──▶ List<Node> path         │
   └──────────────────────────────────────────────────────────────┘

3. NAVIGATION PHASE
   ┌──────────────────────────────────────────────────────────────┐
   │ Path[currentWP] ──▶ Get center position ──▶ Move toward it  │
   │                                                              │
   │ When close enough ──▶ currentWP++ ──▶ Next waypoint         │
   └──────────────────────────────────────────────────────────────┘
```

---

## Component Details

### 1. Octree Structure

The octree recursively divides 3D space into 8 equal parts (octants).

**Why Use Octree?**
- Efficiently identifies empty vs. occupied space
- Adaptive detail: more subdivision where needed
- Fast spatial queries (O(log n) average)

**Subdivision Rules:**
```
IF node contains objects AND node.size > minSize:
    Create 8 children
    Distribute objects to intersecting children
ELSE:
    Stop subdividing (leaf node)
```

**Child Layout (8 octants):**
```
       TOP LAYER (+Y)              BOTTOM LAYER (-Y)
      ┌─────┬─────┐               ┌─────┬─────┐
      │  2  │  3  │               │  6  │  7  │
      │ -+  │ ++  │               │ -+  │ ++  │
      ├─────┼─────┤               ├─────┼─────┤
      │  0  │  1  │               │  4  │  5  │
      │ --  │ +-  │               │ --  │ +-  │
      └─────┴─────┘               └─────┴─────┘
        (-Z side)                   (-Z side)

Child index = (x>0?1:0) + (y>0?0:4) + (z>0?2:0)
```

### 2. Graph Structure

The navigation graph converts spatial data into a traversable network.

**Nodes:**
- Each empty octree leaf becomes a graph node
- Position = center of the octree cell
- Connected to face-adjacent empty cells

**Edges:**
- Bidirectional connections (A↔B stored as A→B and B→A)
- Weight = squared distance between node centers

**Adjacency:**
```
Two nodes are neighbors if they share a face:

    ┌───┐
    │ A │
    ├───┤  ← A and B share this face, they're neighbors
    │ B │
    └───┘

    ┌───┬───┐
    │ A │ C │  ← A and C share a face, neighbors
    └───┴───┘

    ┌───┐
    │ A │   ┌───┐
    └───┘   │ D │  ← A and D don't touch, NOT neighbors
            └───┘
```

### 3. A* Algorithm

A* finds the optimal path by exploring nodes intelligently.

**Core Concept:**
```
f(n) = g(n) + h(n)

Where:
- g(n) = actual cost from START to node n
- h(n) = estimated cost from node n to GOAL (heuristic)
- f(n) = total estimated cost through node n
```

**Algorithm Steps:**
```
1. Initialize:
   - Add START to open set
   - START.g = 0
   - START.h = distance to GOAL
   - START.f = START.h

2. Loop while open set not empty:
   a. Pick node with lowest f from open set (call it CURRENT)
   
   b. If CURRENT is GOAL:
      - Reconstruct path via cameFrom pointers
      - Return SUCCESS
   
   c. Move CURRENT to closed set
   
   d. For each NEIGHBOR of CURRENT:
      - Skip if in closed set
      - Calculate tentative_g = CURRENT.g + distance(CURRENT, NEIGHBOR)
      - If NEIGHBOR not in open set OR tentative_g < NEIGHBOR.g:
        - NEIGHBOR.cameFrom = CURRENT
        - NEIGHBOR.g = tentative_g
        - NEIGHBOR.h = distance to GOAL
        - NEIGHBOR.f = NEIGHBOR.g + NEIGHBOR.h
        - Add NEIGHBOR to open set if not already there

3. If open set empty: Return FAILURE (no path exists)
```

**Visual Example:**
```
START                                               GOAL
  ○ ─────○─────○─────○─────○─────○─────○─────○───── ○
  │      │           g=4   g=5   g=6         │
  │      │           h=4   h=3   h=2         │     
  │      │           f=8   f=8   f=8         │
  │      │                                   │
  ○──────○──────○───────────────────────────○
         g=2    g=3     (blocked by obstacle)
         h=5    h=4
         f=7    f=7  ← These have lower f, explored first!
```

---

## File Structure

### All Files (7 Total)

```
octree_pathfinding/
│
├── Core Logic (DO NOT attach to GameObjects)
│   ├── Octree.cs           # Spatial partitioning structure
│   ├── OctreeNode.cs       # Individual octree cells  
│   ├── Graph.cs            # Navigation network + A* algorithm
│   ├── Node.cs             # Graph vertices (Node) and connections (Edge)
│   └── Utils.cs            # ID generation utilities
│
├── Unity Components
│   ├── CreateOctree.cs     # Builds the navigation system
│   └── FlyTo.cs            # Agent movement controller
│
└── README.md            
```

### File Summary Table

| File | Type | Attach to GameObject? | Purpose |
|------|------|----------------------|---------|
| `Octree.cs` | Class | ❌ No | Builds octree from world objects |
| `OctreeNode.cs` | Class + Struct | ❌ No | Represents octree cells |
| `Graph.cs` | Class | ❌ No | Navigation network + A* algorithm |
| `Node.cs` | Classes | ❌ No | Node (vertex) and Edge (connection) |
| `Utils.cs` | Static Class | ❌ No | Global ID counter |
| `CreateOctree.cs` | MonoBehaviour | ✅ Yes | Unity component - builds system |
| `FlyTo.cs` | MonoBehaviour | ✅ Yes | Unity component - agent navigation |

---

## Unity Setup Guide

### Step 1: Import All Scripts

Copy **all 7 C# files** into your Unity project:

```
Assets/
└── Scripts/
    └── Pathfinding/
        ├── Octree.cs
        ├── OctreeNode.cs
        ├── Graph.cs
        ├── Node.cs
        ├── Utils.cs
        ├── CreateOctree.cs      ← Attach this to GameObject
        └── FlyTo.cs             ← Attach this to GameObject
```

### Step 2: Create Scene Hierarchy

```
Scene Hierarchy:
│
├── OctreeManager              ← Create empty GameObject
│   └── [CreateOctree.cs]      ← Attach script here
│
├── Agent                      ← Your flying object (Cube, Drone, Spaceship, etc.)
│   └── [FlyTo.cs]             ← Attach script here
│
├── Target                     ← Create empty GameObject (navigation destination)
│
└── Obstacles                  ← Parent folder (optional, for organization)
    ├── Building1              ← Must have Collider component!
    ├── Wall1                  ← Must have Collider component!
    ├── Rock1                  ← Must have Collider component!
    └── ...
```

### Step 3: Configure CreateOctree Component

Select **OctreeManager** GameObject and configure in Inspector:

```
┌─────────────────────────────────────────────────────────────┐
│ CreateOctree (Script)                                       │
├─────────────────────────────────────────────────────────────┤
│                                                             │
│ ▼ World Configuration                                       │
│   World Objects                    Size: 3                  │
│     Element 0                      Building1       [○]      │
│     Element 1                      Wall1           [○]      │
│     Element 2                      Rock1           [○]      │
│                                                             │
│   Node Min Size                    5         [====□────]    │
│                                                             │
│ ▼ Debug Visualization                                       │
│   Draw Octree                      ☑                        │
│   Draw Graph                       ☑                        │
│   Log Build Stats                  ☑                        │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```

**IMPORTANT:** Every obstacle in `World Objects` array **MUST** have a **Collider** component!

**Node Min Size Guide:**

| Value | Best For | Precision | Performance |
|-------|----------|-----------|-------------|
| 1-2 | Tight indoor spaces | Very High | Slow |
| 3-5 | Indoor / mixed areas | High | Medium |
| 5-10 | General purpose | Medium | Good |
| 10-20 | Outdoor areas | Low | Fast |
| 20-50 | Large open worlds | Very Low | Very Fast |

### Step 4: Configure FlyTo Component

Select your **Agent** GameObject and configure in Inspector:

```
┌─────────────────────────────────────────────────────────────┐
│ FlyTo (Script)                                              │
├─────────────────────────────────────────────────────────────┤
│                                                             │
│ ▼ Movement Settings                                         │
│   Speed                            20                       │
│   Accuracy                         1                        │
│   Rot Speed                        15                       │
│                                                             │
│ ▼ References                                                │
│   Octree                           OctreeManager   [○]      │
│   Goal Position                    Target          [○]      │
│                                                             │
│ ▼ Debug Settings                                            │
│   Show Path Gizmos                 ☑                        │
│   Debug Logging                    ☑                        │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```

**Movement Settings:**

| Setting | Description | Low Value | High Value |
|---------|-------------|-----------|------------|
| `Speed` | Movement speed (units/sec) | Slow, precise | Fast, may overshoot |
| `Accuracy` | Distance to reach waypoint | Must get very close | Cuts corners early |
| `Rot Speed` | Turning speed | Smooth, slow turns | Snappy, quick turns |

### Step 5: Play and Test

1. Press **Play**
2. Press **SPACE** to navigate to the target
3. Press **R** to rebuild octree (if obstacles moved)
4. Press **ESCAPE** to cancel navigation
5. Enable **Gizmos** in Scene view to see visualization


### Visualization Colors (Scene View with Gizmos)

| Color | Meaning |
|-------|---------|
| Green wireframe | Octree cell boundaries |
| Red solid cubes | Obstacles |
| Blue transparent | Cells containing obstacles (blocked) |
| Yellow spheres | Navigation waypoints |
| Red lines | Navigation connections |
| Cyan lines | Current path |
| Magenta sphere | Current target waypoint |
| Green sphere | Final destination |
