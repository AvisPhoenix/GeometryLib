---
title: "Mathematics of Plane-Plane Intersection"
description: "Subspace projection and 3D geometric resolution for intersecting two planes in N-dimensional space"
---

# Plane-Plane Intersection Mathematics

In 3D Euclidean space, intersecting two non-parallel planes produces a line whose direction is directly given by the cross product of the planes' normal vectors. In $N$-dimensional space ($N > 3$), however, the cross product cannot be used directly because there is no single unique normal vector; instead, there is an $(N-2)$-dimensional orthogonal subspace.

To calculate the intersection line between two planes embedded in $N$ dimensions, `GeometryLib` constructs the minimal 3D affine subspace containing both planes, projects them onto that subspace, solves the intersection in 3D, and maps the resulting line back into the ambient $N$-dimensional space.

---

## 1. Initial Checks and Degeneracy

A plane is defined by an origin point $P_0$ and two linearly independent basis vectors $\mathbf{e}_1, \mathbf{e}_2$:

$$ \mathcal{P} = P_0 + u \mathbf{e}_1 + v \mathbf{e}_2 $$

Given two planes $\mathcal{P}\_1(P_1, \mathbf{e}\_{11}, \mathbf{e}\_{12})$ and $\mathcal{P}\_2(P_2, \mathbf{e}\_{21}, \mathbf{e}\_{22})$:

1. **Parallelism:** We construct the $N \times 4$ matrix $[\mathbf{e}\_{11}, \mathbf{e}\_{12}, \mathbf{e}\_{21}, \mathbf{e}\_{22}]$ and compute its rank via SVD. If the rank is 2, the planes are parallel.
   - If $P_2$ lies in $\mathcal{P}_1$, the planes are identical (infinite intersection).
   - Otherwise, the planes are strictly parallel with no intersection (`NoIntersectionException`).
2. If the planes are not parallel, their intersection (if one exists) is a 1-dimensional line.

---

## 2. Finding the 3D Subspace

When two planes intersect in a line, the affine subspace spanned by both planes has dimension at most 3.

We construct an $N \times 4$ matrix $\mathbf{M}$ containing the basis vectors of $\mathcal{P}_1$ and vectors connecting $P_1$ to points on $\mathcal{P}_2$:

$$ \mathbf{M} = \begin{bmatrix} \mathbf{e}\_{11} & \mathbf{e}\_{12} & (P_2 - P_1) & (P_2 + \mathbf{e}\_{21} - P_1) \end{bmatrix} $$

Using Singular Value Decomposition (`SVDSolver`), we compute an orthonormal $N \times 3$ basis matrix $\mathbf{B} = [\mathbf{b}_1, \mathbf{b}_2, \mathbf{b}_3]$ spanning this 3D subspace.

### Projecting onto the 3D Subspace

Any vector $\mathbf{v} \in \mathbb{R}^N$ lying in this subspace can be represented in 3D coordinates $\mathbf{c} \in \mathbb{R}^3$ via:

$$ \mathbf{c} = \mathbf{B}^T \mathbf{v} $$

We project both planes into 3D:
- $\mathcal{P}\_{1, 3D}$: Origin $\mathbf{p}\_{1}' = \mathbf{B}^T (P_1 - P_1) = \mathbf{0}$, basis $\mathbf{e}\_{11}' = \mathbf{B}^T \mathbf{e}\_{11}$, $\mathbf{e}\_{12}' = \mathbf{B}^T \mathbf{e}\_{12}$.
- $\mathcal{P}\_{2, 3D}$: Origin $\mathbf{p}\_{2}' = \mathbf{B}^T (P_2 - P_1)$, basis $\mathbf{e}\_{21}' = \mathbf{B}^T \mathbf{e}\_{21}$, $\mathbf{e}\_{22}' = \mathbf{B}^T \mathbf{e}\_{22}$.

---

## 3. Intersection in 3D Subspace

In 3D, normal vectors are computed via the cross product:

$$ \mathbf{n}\_1 = \mathbf{e}\_{11}' \times \mathbf{e}\_{12}' $$
$$ \mathbf{n}\_2 = \mathbf{e}\_{21}' \times \mathbf{e}\_{22}' $$

### Direction of the Intersection Line

Because the intersection line lies in both planes, its direction $\mathbf{d}'$ must be perpendicular to both normals:

$$ \mathbf{d}' = \mathbf{n}_1 \times \mathbf{n}_2 $$

If $\|\mathbf{d}'\|^2 \approx 0$, the projected planes are parallel. Otherwise, we normalize: $\hat{\mathbf{d}}' = \frac{\mathbf{d}'}{\|\mathbf{d}'\|}$.

### Finding the Anchor Point on the Line

To uniquely determine the line $L'(t) = \mathbf{p}_{\text{start}}' + t \hat{\mathbf{d}}'$, we find the point closest to the subspace origin by solving the constrained linear system $\mathbf{A} \mathbf{p}' = \mathbf{b}$:

$$
\begin{bmatrix}
\mathbf{n}_1^T \\\\
\mathbf{n}_2^T \\\\
\hat{\mathbf{d}}'^T
\end{bmatrix}
\mathbf{p}' =
\begin{bmatrix}
\mathbf{n}_1 \cdot \mathbf{p}_1' \\\\
\mathbf{n}_2 \cdot \mathbf{p}_2' \\\\
0
\end{bmatrix}
$$

We solve this $3 \times 3$ system using `SVDSolver` for maximum numerical robustness.

---

## 4. Reconstructing the $N$-Dimensional Line

Once $\mathbf{p}_{\text{start}}' \in \mathbb{R}^3$ and $\hat{\mathbf{d}}' \in \mathbb{R}^3$ are computed, we map them back to the ambient $N$-dimensional space:

$$ P_{\text{start}} = P_1 + \mathbf{B} \mathbf{p}_{\text{start}}' $$
$$ \mathbf{d} = \mathbf{B} \hat{\mathbf{d}}' $$

The resulting $N$-dimensional intersection is the line $\mathcal{L}(t) = P_{\text{start}} + t \mathbf{d}$.

---

## Related Topics and API Reference

- [Plane-Line Intersection](planelineintersection.html) — Intersecting planes with linear primitives.
- [Circle-Circle Intersection](circleintersectionmath.html) — Intersecting circles and arcs across planes.
- [Getting Started Guide](getting-started.html) — Quick-start guide and examples.
- C++ API: `GeometryLib::Intersection::intersect(const Plane<T, N>&, const Plane<T, N>&)` in `<GeometryLib/builders/intersections/PlanePlane.hpp>`.
