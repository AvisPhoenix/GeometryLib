---
title: "Mathematics of Line-Circle Intersection"
description: "Mathematical formulation and geometric solver for intersecting lines, rays, segments, and circles in GeometryLib"
---

# Line-Circle Intersection Mathematics

This document explains the mathematical and geometric approach used to compute the intersection points between a linear primitive (line, ray, or segment) and a circle in $N$-dimensional Euclidean space.

## Problem Definition

Given:
- A **Circle** defined by its center $C$, radius $R$, and two orthonormal basis vectors $\mathbf{e}_1, \mathbf{e}_2$ defining its supporting plane.
- A **Line** defined by a base point $A$ and a normalized direction vector $\mathbf{d}$ ($\|\mathbf{d}\| = 1$).

We seek the intersection points $P$ that lie simultaneously on the linear object and the circle boundary.

## Cases

1. **Different Planes:** The linear object and the circle lie in different planes.
2. **Same Plane:** The linear object lies within the supporting plane of the circle.

---

## On Different Planes

To determine whether the line and circle are coplanar, we check whether two distinct points along the line lie within the circle's supporting plane. If not, the line intersects the supporting plane at at most one point.

In this case:
1. Compute the intersection point between the line and the circle's supporting plane (see [Plane-Line Intersection](planelineintersection.html)).
2. If an intersection point exists, test whether it satisfies `circle.isOnPerimeter(P)`.

---

## On the Same Plane

When the line and circle are coplanar, the problem reduces to finding the intersection of a line with the circle within that 2D plane.

### Algebraic Approach

The hypersphere equation in $N$ dimensions is:

$$ \|P - C\|^2 = R^2 $$

The parametric line equation is:

$$ P(t) = A + t \mathbf{d} $$

Substituting the parametric line into the hypersphere equation:

$$ \|(A + t \mathbf{d}) - C\|^2 = R^2 $$
$$ \|(A - C) + t \mathbf{d}\|^2 = R^2 $$

Let $\mathbf{v} = A - C$ be the displacement vector from the circle center to the line anchor point $A$:

$$ \|\mathbf{v} + t \mathbf{d}\|^2 = R^2 $$
$$ (\mathbf{v} + t \mathbf{d}) \cdot (\mathbf{v} + t \mathbf{d}) = R^2 $$
$$ \mathbf{v} \cdot \mathbf{v} + 2t(\mathbf{v} \cdot \mathbf{d}) + t^2(\mathbf{d} \cdot \mathbf{d}) = R^2 $$

Since $\mathbf{d}$ is normalized ($\mathbf{d} \cdot \mathbf{d} = 1$):

$$ t^2 + 2(\mathbf{v} \cdot \mathbf{d})t + (\mathbf{v} \cdot \mathbf{v} - R^2) = 0 $$

This is a standard quadratic equation in $t$:

$$ a t^2 + b t + c = 0 $$

where:
- $a = 1$
- $b = 2(\mathbf{v} \cdot \mathbf{d})$
- $c = \|\mathbf{v}\|^2 - R^2$

The discriminant $\Delta = b^2 - 4ac = 4((\mathbf{v} \cdot \mathbf{d})^2 - \|\mathbf{v}\|^2 + R^2)$ determines the number of solutions:
- $\Delta < 0$: No intersection.
- $\Delta = 0$: Line is tangent to the circle (one intersection point).
- $\Delta > 0$: Two distinct intersection points.

---

### Geometric Approach (Robust Solver)

In `GeometryLib`, we implement a numerically stable geometric solver:

#### 1. Orthogonal Projection of the Center

Find the point on the line closest to the circle center $C$. Let this projection point be $P_{\text{proj}}$.
With $\mathbf{w} = C - A$:

$$ P_{\text{proj}} = A + (\mathbf{w} \cdot \mathbf{d}) \mathbf{d} $$

#### 2. Radial Distance Check

Let $d$ be the perpendicular distance from $C$ to $P_{\text{proj}}$:

$$ d^2 = \|P_{\text{proj}} - C\|^2 $$

- If $d^2 > R^2 + \varepsilon$: The line does not intersect the circle.
- If $|d^2 - R^2| \le \varepsilon$: The line is tangent at $P_{\text{proj}}$.
- If $d^2 < R^2 - \varepsilon$: The line penetrates the circle; two solutions exist.

#### 3. Half-Chord Distance and Point Calculation

Using the Pythagorean theorem on the right-angled triangle formed by $C$, $P_{\text{proj}}$, and an intersection point $P$:

$$ h = \sqrt{R^2 - d^2} $$

The candidate intersection points are located by offseting $h$ along $\mathbf{d}$ from $P_{\text{proj}}$:

$$ P_1 = P_{\text{proj}} + h \mathbf{d} $$
$$ P_2 = P_{\text{proj}} - h \mathbf{d} $$

---

## Domain Bounds & Handling of Rays, Segments, and Arcs

1. **Ray:** Verify that the parameter value $t \ge 0$.
2. **Segment:** Verify that $t \in [0, \|\mathbf{B} - \mathbf{A}\|]$.
3. **Circular Arc:** Verify that each candidate point $P_i$ lies within the arc's angular span via `arc.isOnPerimeter(P_i)`.

---

## Related Topics and API Reference

- [Circle-Circle Intersection](circleintersectionmath.html) — Intersecting pairs of circles and arcs.
- [Plane-Line Intersection](planelineintersection.html) — Intersecting lines with planes in $N$-D.
- [Getting Started Guide](getting-started.html) — Basic usage and build setup.
- C++ API: `GeometryLib::Intersection::intersect(const LinearObj<T, N>&, const CircleObj<T, N>&)` in `<GeometryLib/builders/intersections/LinearCircle.hpp>`.
