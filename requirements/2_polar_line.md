# Requirement 2: Polar Line of a Circle and a Point

This document details the requirements and implementation details for calculating the polar line of a point with respect to a circle in the same plane.

---

## 1. Mathematical Background

Given a 2D plane circle $C$ inside a $N$-dimensions defined by a center $C_{center} \in \mathbb{R}^N$, radius $R \in \mathbb{R}$, and two orthonormal basis vectors $e_1, e_2 \in \mathbb{R}^N$ that span the plane of the circle.
Given a query point $P \in \mathbb{R}^N$ lying in the plane of the circle.

The polar line of the point $P$ with respect to the circle is the line perpendicular to the vector $P - C_{center}$ and passing through a specific point $Q$ defined by geometric inversion.

### Vector Formulation
Let $v = P - C_{center}$.
Since $P$ is in the plane of the circle:
1.  Verify that $P$ is in the plane of the circle. If not, throw `PointNotOnThePlaneException`.
2.  The closest point $Q$ on the polar line to the center $C_{center}$ is given by:
    $$Q = C_{center} + \frac{R^2}{\|v\|^2} v$$
3.  Let the local 2D plane coordinates of $v$ be $x = v \cdot e_1$ and $y = v \cdot e_2$.
    The direction vector of the polar line lies in the plane of the circle and is perpendicular to $v$. In local coordinates, the perpendicular direction is given by $(-y, x)$.
    So the direction vector $u_{dir}$ in $N$-dimensions is:
    $$u_{dir} = -y e_1 + x e_2$$
4.  Normalize $u_{dir}$ to get a unit direction vector $u$:
    $$u = \frac{u_{dir}}{\|u_{dir}\|}$$
    *(Note: $\|u_{dir}\| = \sqrt{x^2 + y^2} = \|v\|$)*
5.  The polar line is represented as `Line<T, N>` with start point $Q$ and end point $Q + u$.

---

## 2. API Design

The polar line calculation should support both static and dynamic versions:
1.  **Static Method:** Integrated into the `CircleObj` class.
2.  **Dynamic Class:** `DPolarLine<T, N>` in `include/GeometryLib/2-M/dynamic/DPolarLine.hpp`.

### Target Locations
*   `CircleObj` class in [include/GeometryLib/2-M/CircleObj.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/2-M/CircleObj.hpp)
*   `DPolarLine` class in `include/GeometryLib/2-M/dynamic/DPolarLine.hpp`

### Signatures

#### `CircleObj<T, N>` Class Method
```cpp
/**
 * @brief Computes the polar line of a point in the same plane with respect to this circle.
 * @param point The query point in N-dimensions (must lie in the plane of the circle).
 * @param epsilon Tolerance for checking if the point lies on the plane.
 * @return Line<T, N> representing the polar line.
 * @throws PointNotOnThePlaneException if the point is not in the plane of the circle.
 * @throws std::invalid_argument if the point is the center of the circle (polar line is at infinity/undefined).
 */
Line<T, N> getPolarLine(const Vector<T, N>& point, T epsilon = T{1e-9}) const;
```

#### `DPolarLine<T, N>` Class
```cpp
template <typename T, std::size_t N>
class DPolarLine : public DLine<T, N> {
public:
    /**
     * @brief Construct a dynamic polar line for a query point relative to a circle.
     */
    DPolarLine(DCircleObj<T, N>* circle, Point<T, N>* point);

    void update() override;

private:
    DCircleObj<T, N>* _circle;
    Point<T, N>* _point;
};
```

---

## 3. Corner Cases & Validations

1.  **Point at Circle Center ($P = C_{center}$):**
    *   *Static:* Throw `std::invalid_argument` if $\|v\| < \epsilon$.
    *   *Dynamic:* In `update()`, check if $\|v\| < \epsilon$. If so, set `exists_ = false` instead of throwing.
2.  **Point Not on Plane:**
    *   *Static:* Throw `PointNotOnThePlaneException` if point is not in plane.
    *   *Dynamic:* In `update()`, check if the point lies in the circle's plane. If not, set `exists_ = false` instead of throwing.
3.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, verify that both `_circle->exists()` and `_point->exists()` are true. If either is false, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/2-M/CircleTests.cpp`:
*   **Static Tests:**
    *   **Point on perimeter:** Verify that the polar line is tangent to the circle at that point.
    *   **Point outside circle:** Verify the polar line is secant and passes through the expected points of tangency.
    *   **Point inside circle:** Verify the polar line is outside the circle.
    *   **Point at center:** Verify `std::invalid_argument` is thrown.
    *   **Point not on plane:** Verify `PointNotOnThePlaneException` is thrown.
    *   **N-Dimensional Circle:** Verify it works for circles embedded in 3D or higher spaces.
*   **Dynamic Tests:**
    *   Verify `DPolarLine` updates its position and orientation when the dynamic circle or point moves.
    *   Verify `exists()` returns false if either the circle or the point ceases to exist.
    *   Verify `exists()` returns false if the point moves to the circle center, or moves out of the circle's plane.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add static and dynamic polar line calculations to the circle geometry modules.

Instructions:
1. Review the math formulation for polar lines of circles in N-dimensions.
2. Locate the `CircleObj` class in `include/GeometryLib/2-M/CircleObj.hpp` and `DLine` in `include/GeometryLib/1-M/dynamic/DLine.hpp`.
3. Plan the addition of the static `getPolarLine` method to `CircleObj`.
4. Create the new class `DPolarLine<T, N>` in `include/GeometryLib/2-M/dynamic/DPolarLine.hpp`.
5. Ensure `DPolarLine` inherits from `DLine<T, N>` and overrides `update()` to handle null pointers, dependency existence, and validation of center-coincidence or plane misalignment.
6. Write a step-by-step checklist to implement the classes and add unit tests in `tests/2-M/CircleTests.cpp`.
```
