# Drone-collision-detection
Efficient pointer-based collision detection for large drone fleets

## Overview
This project implements a **real-time collision detection algorithm** for large swarms of UAVs (drones). It identifies the **two closest drones** in a 3D space using a **pointer-based sliding window approach** after sorting by the X-axis.

The algorithm avoids the naive O(N²) approach by reducing comparisons, making it suitable for **embedded systems with strict memory constraints**.

## Features
- Dynamic memory allocation for large drone swarms
- No array indexing; uses **pointer arithmetic**
- Sliding window optimization to reduce computational load
- Efficient distance calculation using squared distances

