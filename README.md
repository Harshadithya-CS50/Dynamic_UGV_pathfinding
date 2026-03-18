# UGV Path Planning in Dynamic Environments using D* Lite

This project extends grid-based path planning for an Unmanned Ground Vehicle (UGV) to handle dynamic and unknown obstacles. Unlike static planning, the UGV can detect changes in the environment and replan its path efficiently while moving.

---

## Overview

- The environment is a 2D grid (e.g., 70×70)
- Each cell represents:
  - 0 → free space  
  - 1 → obstacle  
- Obstacles may be:
  - Initially unknown  
  - Dynamically introduced during execution  

---

## Algorithm Used: D* Lite

D* Lite is an incremental path planning algorithm designed for dynamic environments.

It improves upon A* by:
- Reusing previous computations  
- Updating only affected nodes when changes occur  
- Avoiding full recomputation of the path  

---

## Key Concepts

- g(n): current best-known cost from node to goal  
- rhs(n): one-step lookahead value  
- Priority queue (U): stores nodes to be processed

The algorithm maintains consistency using:

g(n) = rhs(n)


Nodes where this is not true are updated during replanning.

---

## How It Works

1. Generate a grid with obstacles  
2. Define:
   - Start → (0, 0)  
   - Goal → (n-1, n-1)  
3. Initialize D* Lite from goal to start  
4. Compute initial shortest path  
5. Move the UGV step-by-step  
6. Detect new obstacles during movement  
7. Update affected nodes  
8. Recompute only necessary parts of the path  
9. Continue until the goal is reached  

---

## Dynamic Obstacle Handling

- New obstacles are introduced randomly during execution  
- The algorithm updates the grid  
- Only impacted nodes are recalculated  
- A new optimal path is generated efficiently  

---

## Measures of Effectiveness (MoE)

- Path Availability → whether a valid path exists  
- Replanning Capability → ability to adapt to changes  
- Execution Time → total computation time  
- Path Continuity → smooth transition after replanning  

---

## Output

- Console output showing:
  - Initial path availability  
  - Replanned path availability  
  - Execution time  

- Graph visualization of:
  - Updated grid with obstacles  
  - Start position  
  - Goal position  
  - Final replanned path  

---

You can adjust parameters in the code:

Ex:-
run_dstar(size=70, density=0.2)


