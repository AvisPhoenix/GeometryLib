---
title: "Mathematics of Circle-Circle Intersection"
description: "Geometric and algebraic derivation for intersecting pairs of circles and arcs in GeometryLib"
---

# Mathematics of Circle-Circle Intersection

This document explains the geometric and algebraic approach used to find the intersection points of two circles (or arcs) in `GeometryLib`.

## Problem Statement

Given two circles in $N$-dimensional Euclidean space:
- **Circle 1:** Center $C_1$, Radius $r_1$
- **Circle 2:** Center $C_2$, Radius $r_2$

We want to find the intersection points $P_1, P_2$.

## Initial Checks and Setup {#s1}

First, calculate the displacement vector between centers and its Euclidean distance:

$$ \mathbf{d} = C_2 - C_1 $$
$$ d = \|\mathbf{d}\| $$

Conditions for intersection:

1. **No intersection**: $d > r_1 + r_2$ (too far apart) or $d < |r_1 - r_2|$ (one circle strictly inside the other). Note that this bounding test on the enclosing hyperspheres is sufficient to immediately rule out any intersection.

2. **Tangent**:
   - **Outside tangent**: $d = r_1 + r_2$ (exactly 1 point or none if in different planes).
   - **Inside tangent**: $d = |r_1 - r_2|$ (exactly 1 point or none if in different planes).

3. **Different Planes**: If the circles lie in different planes, any intersection must lie on the line formed by the intersection of the two supporting planes (producing 0, 1, or 2 points).

4. **Same Plane**:
   - **Concentric**: $d \approx 0$ and $r_1 = r_2$ (identical circles; infinite intersection points).
   - **Intersecting**: $|r_1 - r_2| < d < r_1 + r_2$ (two distinct intersection points).

## Tangent Cases

### Outside Tangent

![Outside tangent](img/o_tangent_circles.png)

In this case, the single tangent contact point lies along the segment connecting the two centers:

$$ P = C_1 + \frac{r_1}{d} \mathbf{d} $$

### Inside Tangent

![Inside tangent](img/i_tangent_circles.png)

Here the intersection lies along the line connecting the centers, directed according to which circle encloses the other:

- If $d + r_1 = r_2$ (Circle 2 encloses Circle 1):
  $$ P = C_1 - \frac{r_1}{d} \mathbf{d} $$

- If $d + r_2 = r_1$ (Circle 1 encloses Circle 2):
  $$ P = C_1 + \frac{r_1}{d} \mathbf{d} $$

If the circles lie in different planes, we additionally verify whether the candidate point lies within the perimeter tolerance of both circles.

## Different Planes

![Over Different Planes](img/circlesDiffPlanes.png)

When the circles lie on different planes, the following cases can occur:

1. The supporting planes are parallel (no intersection possible).
2. The supporting planes intersect along a line.

If the planes intersect along a line, any intersection points between the two circles must also lie on that intersection line. The algorithm proceeds as follows:
1. Compute the intersection line between the two planes (see [Plane-Plane Intersection](planeplaneintersectionmath.html)).
2. Compute the intersection between that line and the first circle (see [Line-Circle Intersection](linecircleintersectionmath.html)).
3. Verify whether each resulting point also lies on the perimeter of the second circle.

## Geometric Decomposition in the Same Plane {#s2}

If the circles lie in the same plane, the chord connecting the intersection points (the radical axis) is perpendicular to $\mathbf{d}$. Let $P'$ be the orthogonal projection of the intersection points onto the line segment connecting $C_1$ and $C_2$.

Let:
- $a$ be the distance from $C_1$ to $P'$.
- $h$ be the perpendicular distance from $P'$ to the intersection points $P_1, P_2$.

![Same plane setup](img/circleintersect.png)

Using the Pythagorean theorem on the two right-angled triangles:

1. $r_1^2 = a^2 + h^2$
2. $r_2^2 = (d - a)^2 + h^2$

### Solving for $a$

Subtracting the second equation from the first:

$$ r_1^2 - r_2^2 = a^2 - (d - a)^2 $$
$$ r_1^2 - r_2^2 = a^2 - (d^2 - 2da + a^2) $$
$$ r_1^2 - r_2^2 = 2da - d^2 $$
$$ a = \frac{r_1^2 - r_2^2 + d^2}{2d} $$

### Solving for $h$

Substituting $a$ back into equation 1:

$$ h = \sqrt{r_1^2 - a^2} $$

### Vector Construction

#### The Projection Point $P'$

$$ P' = C_1 + a \cdot \hat{\mathbf{d}} $$

where $\hat{\mathbf{d}} = \frac{\mathbf{d}}{d}$ is the unit vector directed from $C_1$ to $C_2$.

#### The In-Plane Perpendicular Vector $\mathbf{v}_{\text{perp}}$

In 2D, this is a standard $90^\circ$ perpendicular rotation. In 3D (and $N$-D), using the circle's orthonormal basis vectors $\mathbf{e}_1$ and $\mathbf{e}_2$:

$$ \mathbf{v}_{\text{perp}} = \mathbf{e}_2 (\mathbf{d} \cdot \mathbf{e}_1) - \mathbf{e}_1 (\mathbf{d} \cdot \mathbf{e}_2) $$

After computing, $\mathbf{v}_{\text{perp}}$ is normalized: $\hat{\mathbf{v}}_{\text{perp}} = \frac{\mathbf{v}_{\text{perp}}}{\|\mathbf{v}_{\text{perp}}\|}$.

### Final Coordinates

The two intersection points are:

$$ P_1 = P' + h \cdot \hat{\mathbf{v}}_{\text{perp}} $$
$$ P_2 = P' - h \cdot \hat{\mathbf{v}}_{\text{perp}} $$

## Arc Specialization

For `Arc` primitives, each candidate intersection point $P$ is tested against `arc.isOnPerimeter(P)`. This validates that $P$ lies within the angular sweep $[\theta_{\text{start}}, \theta_{\text{end}}]$ of the arc, allowing `GeometryLib` to reuse the unified circle-circle intersection solver transparently for circular arcs.

---

## Related Topics and API Reference

- [Line-Circle Intersection](linecircleintersectionmath.html) — Linear primitive intersections with circles and arcs.
- [Plane-Plane Intersection](planeplaneintersectionmath.html) — Plane-plane intersection in $N$-dimensional space.
- [Getting Started Guide](getting-started.html) — Overview and CMake integration.
- C++ API: `GeometryLib::Intersection::intersect(const Circle<T, N>&, const Circle<T, N>&)` in `<GeometryLib/builders/intersections/CircleCircle.hpp>`.
