# Requirement 7: Point Reflection Builder

This document details the requirements and implementation details for a builder to calculate the reflection of a point. Three types of reflections are supported: by a line, by a point, and by a circle.

---

## 1. Mathematical Background

Reflection operations map a query point $A$ to a reflected point $A'$ based on a reference geometric object.

### Reflection by a Line
Given a line $L$ and a query point $A \in \mathbb{R}^N$:
The reflection of $A$ across $L$ is the point $A'$ such that the midpoint of the segment $AA'$ is the projection of $A$ onto $L$.
$$A' = 2 \operatorname{proj}_L(A) - A$$

### Reflection by a Point (Central Reflection)
Given a center point $C \in \mathbb{R}^N$ and a query point $A \in \mathbb{R}^N$:
The reflection of $A$ across the point $C$ is the point $A'$ such that $C$ is the midpoint of the segment $AA'$.
$$A' = 2 C - A$$

### Reflection by a Circle (Circular Inversion)
Given a circle with center $O \in \mathbb{R}^N$ and radius $R \in \mathbb{R}$, and a query point $A \in \mathbb{R}^N$ lying in the plane of the circle:
The circular reflection (inversion) of $A$ across the circle is the point $A'$ lying on the ray $OA$ such that the product of their distances from $O$ is equal to the square of the radius.
$$d(O, A) \cdot d(O, A') = R^2$$
Vector formulation:
$$A' = O + \frac{R^2}{\|A - O\|^2} (A - O)$$
*   If $A$ lies on the circle boundary ($\|A - O\| = R$), then $A' = A$.
*   If $A$ lies inside the circle, $A'$ lies outside, and vice versa.
*   If $A = O$, the reflection is at infinity (undefined).

---

## 2. API Design

The reflection calculations should support both static and dynamic versions:
1.  **Static Helper Functions:** Templated functions in `include/GeometryLib/builders/Point.hpp` or `include/GeometryLib/builders/ReflectionBuilder.hpp`.
2.  **Dynamic Classes:**
    - `DReflectionPoint<T, N>`: Reflects a point across a dynamic line (already defined in `include/GeometryLib/dynamic/DReflectionPoint.hpp`).
    - `DCentralReflectionPoint<T, N>`: Reflects a point across another dynamic point (center).
    - `DCircleReflectionPoint<T, N>`: Reflects a point across a dynamic circle.

### Target Locations
*   Static builders: `include/GeometryLib/builders/Point.hpp`
*   Dynamic classes: `include/GeometryLib/dynamic/DReflectionPoint.hpp`, `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp`, `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp`

### Signatures

#### Static Overloads
```cpp
namespace GeometryLib {
template <typename T, std::size_t N>
Vector<T, N> reflect(const Vector<T, N>& A, const Line<T, N>& L);

template <typename T, std::size_t N>
Vector<T, N> reflect(const Vector<T, N>& A, const Vector<T, N>& C);

template <typename T, std::size_t N>
Vector<T, N> reflect(const Vector<T, N>& A, const CircleObj<T, N>& circle, T epsilon = T{1e-9});
}
```

#### Dynamic Classes
```cpp
template <typename T, std::size_t N>
class DCentralReflectionPoint : public Point<T, N> {
public:
    DCentralReflectionPoint(Point<T, N>* A, Point<T, N>* C);
    void update() override;
private:
    Point<T, N>* _A;
    Point<T, N>* _C;
};

template <typename T, std::size_t N>
class DCircleReflectionPoint : public Point<T, N> {
public:
    DCircleReflectionPoint(Point<T, N>* A, DCircleObj<T, N>* circle);
    void update() override;
private:
    Point<T, N>* _A;
    DCircleObj<T, N>* _circle;
};
```

---

## 3. Corner Cases & Validations

1.  **Reflection by Circle - Point at Center:**
    *   *Static:* Throw `std::invalid_argument` if $\|A - O\| < \epsilon$.
    *   *Dynamic:* In `update()`, check if $\|A - O\| < \epsilon$. If so, set `exists_ = false`.
2.  **Reflection by Circle - Point Not on Plane:**
    *   *Static:* Throw `PointNotOnThePlaneException` if the point is not in the circle's plane.
    *   *Dynamic:* In `update()`, check if the point lies in the circle's plane. If not, set `exists_ = false`.
3.  **Reflection by Point - Coincident Point:**
    If $A = C$, the reflection $A' = C$ is valid and should succeed.
4.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, check if all dependency pointer parameters exist. If any do not exist, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/builders/ReflectionTests.cpp` (or `tests/builders/PointTests.cpp`):
*   **Static Tests:**
    *   **Line Reflection:** Test reflection of various points across horizontal, vertical, and diagonal lines.
    *   **Point Reflection:** Test reflection across the origin and other arbitrary points.
    *   **Circle Reflection:** Verify inversion mapping, boundary invariance, and exceptions for center point or out-of-plane query points.
*   **Dynamic Tests:**
    *   Verify `DCentralReflectionPoint` updates its position as the query point or center point moves.
    *   Verify `DCircleReflectionPoint` updates its position as the circle center, radius, or query point moves.
    *   Verify `exists()` returns false if any dependency does not exist, or if the query point of a circle reflection moves to the circle center.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add static and dynamic point reflection features to the library.

Instructions:
1. Locate `include/GeometryLib/builders/Point.hpp` and review the existing line reflection function.
2. Implement static overloads for `reflect()` (across a line, a point, and a circle) in `Point.hpp`.
3. Create dynamic reflection point classes: `DCentralReflectionPoint<T, N>` in `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp` and `DCircleReflectionPoint<T, N>` in `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp`.
4. Ensure all dynamic classes inherit from `Point<T, N>`, hold dependency pointers, and override `update()` to validate dependency existence and geometric constraints, setting `exists_ = false` on failure.
5. Plan comprehensive unit tests in `tests/builders/ReflectionTests.cpp` to verify all static and dynamic reflections, including dependency propagation and edge cases.
```
