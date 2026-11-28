# Requirement 1: Barycentric Coordinates of a Point on a Triangle

This document details the requirements and implementation details for calculating the barycentric coordinates of a point with respect to a triangle in $N$-dimensions.

---

## 1. Mathematical Background

Given a triangle $T$ defined by three vertices $v_0, v_1, v_2 \in \mathbb{R}^N$ and a query point $P \in \mathbb{R}^N$:
The barycentric coordinates of $P$ with respect to $T$ are three real numbers $(\lambda_0, \lambda_1, \lambda_2)$ such that:
$$P = \lambda_0 v_0 + \lambda_1 v_1 + \lambda_2 v_2$$
$$\lambda_0 + \lambda_1 + \lambda_2 = 1$$
This means $P$ is inside the plane define by the triangle, or Line if the triangle is defined by three colinear points.

### $N$-Dimensional Vector Formulation
Since $\lambda_0 = 1 - \lambda_1 - \lambda_2$, we substitute to get:
$$P = (1 - \lambda_1 - \lambda_2) v_0 + \lambda_1 v_1 + \lambda_2 v_2$$
$$P - v_0 = \lambda_1 (v_1 - v_0) + \lambda_2 (v_2 - v_0)$$

Let:
*   $e_1 = v_1 - v_0$ (edge vector 1)
*   $e_2 = v_2 - v_0$ (edge vector 2)
*   $v = P - v_0$ (vector from vertex 0 to point)

We obtain the linear system of equations:
$$\lambda_1 e_1 + \lambda_2 e_2 = v$$

In matrix form, $A \lambda = v$ where $A = [e_1 \quad e_2]$ is an $N \times 2$ matrix and $\lambda = [\lambda_1 \quad \lambda_2]^T$.
To solve this in $N$-dimensions, we use the normal equations:
$$A^T A \lambda = A^T v$$

Let $A^T A$ be the $2 \times 2$ matrix:
$$A^T A = \begin{bmatrix} e_1 \cdot e_1 & e_1 \cdot e_2 \\ e_1 \cdot e_2 & e_2 \cdot e_2 \end{bmatrix}$$
And the right-hand side vector:
$$A^T v = \begin{bmatrix} e_1 \cdot v \\ e_2 \cdot v \end{bmatrix}$$

We can solve this $2 \times 2$ system using Cramer's rule:
Let:
*   $a = e_1 \cdot e_1$
*   $b = e_1 \cdot e_2$
*   $c = e_2 \cdot e_2$
*   $d = e_1 \cdot v$
*   $e = e_2 \cdot v$

The determinant of the system is:
$$D = ac - b^2$$

If $D$ is close to zero ($|D| < \epsilon$), the triangle is degenerate (collinear or coincident vertices).

Otherwise, the solution is:
$$\lambda_1 = \frac{d \cdot c - b \cdot e}{D}$$
$$\lambda_2 = \frac{a \cdot e - b \cdot d}{D}$$
$$\lambda_0 = 1 - \lambda_1 - \lambda_2$$

---

## 2. API Design

The barycentric coordinates calculation should support both static and dynamic versions:
1.  **Static Method:** Integrated into the `Triangle` class.
2.  **Dynamic Class:** `DBarycentricCoordinates<T, N>` in `include/GeometryLib/2-M/dynamic/DBarycentricCoordinates.hpp`.

### Target Locations
*   `Triangle` class in [include/GeometryLib/2-M/Triangle.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/2-M/Triangle.hpp)
*   `DBarycentricCoordinates` class in `include/GeometryLib/2-M/dynamic/DBarycentricCoordinates.hpp`

### Signatures

#### `Triangle<T, N>` Class Method
```cpp
/**
 * @brief Computes the barycentric coordinates of a point with respect to this triangle.
 * @param point The query point in N-dimensions.
 * @param epsilon Tolerance for checking if the point lies on the plane of the triangle.
 * @return Vector<T, 3> containing [lambda_0, lambda_1, lambda_2].
 * @throws PointNotOnThePlaneException if the point is not in the plane of the triangle.
 * @throws std::runtime_error or DegenerateTriangleException if the triangle is degenerate.
 */
Vector<T, 3> getBarycentricCoordinates(const Vector<T, N>& point, T epsilon = T{1e-9}) const;
```

#### `DBarycentricCoordinates<T, N>` Class
```cpp
template <typename T, std::size_t N>
class DBarycentricCoordinates : public DVector<T, 3> {
public:
    /**
     * @brief Construct dynamic barycentric coordinates for a query point relative to a triangle.
     */
    DBarycentricCoordinates(DTriangle<T, N>* triangle, Point<T, N>* point);

    void update() override;

private:
    DTriangle<T, N>* _triangle;
    Point<T, N>* _point;
};
```

---

## 3. Corner Cases & Validations

1.  **Point Not on Plane:**
    *   *Static:* Throw `PointNotOnThePlaneException` if $\|P - P'\| > \epsilon$.
    *   *Dynamic:* In `update()`, check if the point lies in the plane of the triangle. If not, set `exists_ = false` instead of throwing.
2.  **Degenerate Triangle:**
    *   *Static:* Throw a degenerate exception (or `std::runtime_error`) if the system determinant $|D| < \epsilon$.
    *   *Dynamic:* In `update()`, check if $|D| < \epsilon$. If so, set `exists_ = false` instead of throwing.
3.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, verify that both `_triangle->exists()` and `_point->exists()` are true. If either is false, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/2-M/PolygonTests.cpp`:
*   **Static Tests:**
    *   **Vertex points:** The barycentric coordinates of $v_0$ should be $(1, 0, 0)$.
    *   **Edge midpoint:** The barycentric coordinates of $(v_0 + v_1)/2$ should be $(0.5, 0.5, 0)$.
    *   **Centroid:** The centroid should have coordinates $(1/3, 1/3, 1/3)$.
    *   **Exterior points:** Verify coordinates are calculated correctly (with at least one negative coordinate).
    *   **Point not on plane:** Verify `PointNotOnThePlaneException` is thrown for 3D/4D triangles.
    *   **Degenerate triangle:** Verify exception is thrown when vertices are collinear.
*   **Dynamic Tests:**
    *   Verify `DBarycentricCoordinates` updates correctly when triangle vertices or query point move.
    *   Verify `exists()` returns false if any vertex of the dynamic triangle does not exist, or the query point does not exist.
    *   Verify `exists()` returns false if the query point moves off the triangle's plane or the triangle becomes collinear.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add the static and dynamic barycentric coordinates calculations to the library.

Instructions:
1. Review the math formulation for barycentric coordinates in N-dimensions using the normal equations A^T A \lambda = A^T v.
2. Locate the `Triangle` class in `include/GeometryLib/2-M/Triangle.hpp`.
3. Plan the addition of the `getBarycentricCoordinates` method to `Triangle`.
4. Create the new class `DBarycentricCoordinates<T, N>` in `include/GeometryLib/2-M/dynamic/DBarycentricCoordinates.hpp`.
5. Ensure `DBarycentricCoordinates` inherits from `DVector<T, 3>` and overrides `update()` to handle null pointers, dependency availability, and geometric validation (triangle degeneracy and plane alignment).
6. Write a step-by-step checklist to update the header files, handle corner cases, and add comprehensive unit tests in `tests/2-M/PolygonTests.cpp`.
```

