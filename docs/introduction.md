---
title: Introduction
description: Welcome to GeometryLib
---

![GeometryLib Logo](/assets/Icon.png "GeometryLib")
# GeometryLib

A high-performance, template-based C++ dynamic library for efficient geometric operations, vector, and matrix algebra. Built with SOLID principles and optimized for multi-platform usage. This library used AI guided generation content with AntiGravity, but not all the code was IA generated.

## Features

- **Dynamic Library**: Support for SHARED library builds with visibility macros for Windows (DLL) and Linux/macOS.
- **Templated Dimensions**: Fix matrix and vector sizes at compile-time using `std::array` for maximum performance.
- **Comprehensive Geometry**:
    - **1-Manifold**: Circle, Arc, Line, Ray, Segment.
    - **2-Manifold**: Plane, Plane3D (specialized for 3D space).
- **Core Operations**:
    - Vector: Addition, subtraction, dot product, scalar product, norms ($L_1, L_2, (L_{2})^2$), and projection.
    - Matrix: Addition, subtraction, matrix multiplication, scalar product, determinant, transpose, and row/column accessors.
- **Advanced Solvers**:
    - **SVDSolver**: Jacobi-based Singular Value Decomposition for solving linear systems ($Ax = b$), finding matrix rank, and calculating orthonormal bases for column/row spaces.
- **Dynamic & Reactive Geometry**:
    - **Dynamic Objects**: Base class for objects that update reactively.
    - **Generational Lifecycle Management**: Rust-inspired `DynamicPool`, `DynamicHandle`, and `DynamicRef` for $O(1)$ memory safety and ABA prevention.
    - **Shared Dynamic Logic**: `DynamicLogic` for standardized reactive updates (bisectors, parallel, orthogonal).
    - **Specialized Dynamic Primitives**: `DIntersectPoint` (intersection of dynamic objects), `DReflectionPoint` (reflection across linear objects), `DDistancePoint` (point at specific distance), dynamic conic sections, planes, and polygons.
- **Unified Intersection Logic**: Clean, modular intersection builders for mixing various geometric types.
- **Performance Optimized**: Competitive benchmarks against Eigen 3.
- **Clean Code**: Adheres to the 5-line function principle and SOLID design.

## Project Structure

- `include/GeometryLib/`:
    - `1-M/`: 1-Manifold objects (Line, Ray, Segment, etc.)
    - `2-M/`: 2-Manifold objects (Plane, Plane3D, Circle, Arc, etc.)
    - `builders/`: Factories for creating geometric objects and calculating intersections.
    - `dynamic/`: Reactive geometry system.
    - `solvers/`: Mathematical solvers (SVD, etc.).
    - `Vector.hpp`, `Matrix.hpp`: Core linear algebra.
