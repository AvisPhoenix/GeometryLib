---
title: "Mathematics of Plane-Line Intersection"
description: "Formulation and solver for computing intersections between planes and linear primitives in N dimensions"
---

# Plane-Line Intersection Calculation

The intersection between a plane $\mathcal{P}$ and a line $\mathcal{L}$ in $N$-dimensional space is a point $\mathbf{X}$ that simultaneously satisfies the parametric representations of both objects.

## Definitions

A plane in $N$ dimensions is defined by an origin point $P_0$ and two linearly independent directional basis vectors $\mathbf{e}_1$ and $\mathbf{e}_2$. Any point $\mathbf{X}$ on the plane can be expressed parametrically as:

$$ \mathbf{X}(u, v) = P_0 + u \mathbf{e}_1 + v \mathbf{e}_2 \quad (u, v \in \mathbb{R}) $$

A line is defined by a base point $L_0$ and a direction vector $\mathbf{d}$. Any point $\mathbf{X}$ on the line can be expressed as:

$$ \mathbf{X}(t) = L_0 + t \mathbf{d} \quad (t \in \mathbb{R}) $$

---

## Solving in $N$ Dimensions

### The Linear System

Equating the parametric equations at the intersection point yields:

$$ P_0 + u \mathbf{e}_1 + v \mathbf{e}_2 = L_0 + t \mathbf{d} $$

Rearranging terms:

$$ u \mathbf{e}_1 + v \mathbf{e}_2 - t \mathbf{d} = L_0 - P_0 $$

In matrix form $\mathbf{M} \mathbf{s} = \mathbf{b}$:

$$ \begin{bmatrix} \mathbf{e}_1 & \mathbf{e}_2 & -\mathbf{d} \end{bmatrix} \begin{bmatrix} u \\ v \\ t \end{bmatrix} = L_0 - P_0 $$

Where:
- $\mathbf{M} = \begin{bmatrix} \mathbf{e}_1 & \mathbf{e}_2 & -\mathbf{d} \end{bmatrix}$ is an $N \times 3$ column matrix.
- $\mathbf{s} = [u, v, t]^T$ is the $3 \times 1$ vector of unknowns.
- $\mathbf{b} = L_0 - P_0$ is the $N \times 1$ displacement vector.

### SVD Solution

For $N \ge 3$, the system $\mathbf{M}\mathbf{s} = \mathbf{b}$ is generally overdetermined. `GeometryLib` solves this using `SVDSolver` (Jacobi Singular Value Decomposition):

1. **Rank Check:** If $\operatorname{rank}(\mathbf{M}) < 3$, the direction vector $\mathbf{d}$ lies in the plane subspace:
   - If $L_0$ also lies in the plane, the entire line is contained within the plane (`LineInPlaneException`).
   - Otherwise, the line is strictly parallel to the plane (`NoIntersectionException`).
2. **Residual Check:** If the least-squares residual $\|\mathbf{M}\mathbf{s} - \mathbf{b}\|$ exceeds numerical tolerance $\varepsilon$, the line does not intersect the plane in $N$-D space.
3. **Point Evaluation:** With parameter $t = \mathbf{s}[2]$, the intersection point is:

$$ \mathbf{X} = L_0 + t \mathbf{d} $$

---

## Optimized 3D Specialization

In 3D Euclidean space ($N = 3$), the plane's normal vector $\mathbf{n} = \mathbf{e}_1 \times \mathbf{e}_2$ enables an $O(1)$ scalar formula without matrix decomposition.

The implicit plane equation is:

$$ (\mathbf{X} - P_0) \cdot \mathbf{n} = 0 $$

Substituting the line equation $\mathbf{X}(t) = L_0 + t \mathbf{d}$:

$$ (L_0 + t \mathbf{d} - P_0) \cdot \mathbf{n} = 0 $$
$$ (L_0 - P_0) \cdot \mathbf{n} + t (\mathbf{d} \cdot \mathbf{n}) = 0 $$
$$ t (\mathbf{d} \cdot \mathbf{n}) = (P_0 - L_0) \cdot \mathbf{n} $$

Solving for parameter $t$:

$$ t = \frac{(P_0 - L_0) \cdot \mathbf{n}}{\mathbf{d} \cdot \mathbf{n}} $$

### Edge Cases:
- **$\mathbf{d} \cdot \mathbf{n} \approx 0$**: The line is parallel to the plane.
  - If $(P_0 - L_0) \cdot \mathbf{n} \approx 0$, the line lies entirely within the plane (`LineInPlaneException`).
  - Otherwise, no intersection exists (`NoIntersectionException`).
- **Standard case**: $\mathbf{X} = L_0 + t \mathbf{d}$. For `Ray` or `Segment`, $t$ is verified against the respective boundary domain ($t \ge 0$ or $t \in [0, \|\mathbf{B} - \mathbf{A}\|]$).

---

## Related Topics and API Reference

- [Plane-Plane Intersection](planeplaneintersectionmath.html) — Intersecting pairs of planes in $N$-D.
- [Line-Circle Intersection](linecircleintersectionmath.html) — Intersecting lines with circular curves.
- [Getting Started Guide](getting-started.html) — Quick-start guide and examples.
- C++ API: `GeometryLib::Intersection::intersect(const Plane<T, N>&, const LinearObj<T, N>&)` in `<GeometryLib/builders/intersections/PlaneLine.hpp>`.
