# Requirement 5: 2D Parabola Class

This document details the requirements and implementation details for a 2D Parabola class defined by a focus point and a directrix line in $N$-dimensions.

---

## 1. Mathematical Background

A parabola is defined as the locus of points $P$ in a plane such that the distance from $P$ to a fixed point $F$ (the focus) is equal to the distance from $P$ to a fixed line $L$ (the directrix).
$$d(P, F) = d(P, L)$$
where:
*   $F \in \mathbb{R}^N$ is the focus point.
*   $L$ is the directrix line (represented by `Line<T, N>`).
*   For a valid non-degenerate parabola, the focus $F$ must not lie on the directrix line $L$. If $F$ lies on $L$, the parabola degenerates into a ray (or line) perpendicular to $L$ originating from $F$.

The plane of the parabola is the 2D plane containing the focus $F$ and the directrix line $L$.

### Geometric Parameters
Let $V_p$ be the projection of the focus $F$ onto the directrix line $L$:
$$V_p = L.\text{getProjection}(F)$$
*   **Vertex:** The midpoint between $F$ and $V_p$:
    $$V = \frac{F + V_p}{2}$$
*   **Focal Parameter ($p$):** The distance from the focus to the directrix:
    $$p = \|F - V_p\|$$
*   **Axis of Symmetry:** The line passing through $F$ and $V_p$.
*   **Local Coordinate System:**
    *   Origin: Vertex $V$
    *   $e_1$: Unit vector pointing from $V_p$ to $F$ (along the axis of symmetry):
        $$e_1 = \frac{F - V_p}{p}$$
    *   $e_2$: Unit direction vector of the directrix line $L$.
    Note that $e_1$ and $e_2$ are orthonormal.

### Parametric Equation
In the local coordinate system, any point on the parabola satisfies $x_2^2 = 2px_1$, where $x_1$ is the coordinate along $e_1$ and $x_2$ is the coordinate along $e_2$.
A point on the parabola parameterized by $t \in \mathbb{R}$ (where $t$ represents the distance along the directrix direction $e_2$) is:
$$P(t) = V + \frac{t^2}{2p} e_1 + t e_2$$

---

## 2. API Design

The parabola functionality should consist of:
1.  A core template class `Parabola<T, N>` in `include/GeometryLib/2-M/Parabola.hpp`.
2.  A specialized class `Parabola2D<T>` in `include/GeometryLib/2-M/2D/Parabola2D.hpp` which sets $N=2$.

### Target Locations
*   `Parabola` class: `include/GeometryLib/2-M/Parabola.hpp`
*   `Parabola2D` class: `include/GeometryLib/2-M/2D/Parabola2D.hpp`

### Method Signatures

#### `Parabola<T, N>` Class
```cpp
template <Real T, std::size_t N>
class Parabola {
public:
    /**
     * @brief Construct a Parabola from a focus point and a directrix line.
     * @throws std::invalid_argument if the focus point lies on the directrix line.
     */
    Parabola(const Vector<T, N>& focus, const Line<T, N>& directrix);

    Vector<T, N> getFocus() const { return focus; }
    Line<T, N> getDirectrix() const { return directrix; }
    Vector<T, N> getVertex() const { return vertex; }
    T getFocalParameter() const { return p; }
    
    /**
     * @brief Get point on the parabola for parameter t (distance along directrix).
     */
    Vector<T, N> getPoint(T t) const;
    
    /**
     * @brief Returns true if the point lies on the parabola.
     */
    bool isOnParabola(const Vector<T, N>& P, T epsilon = T{1e-8}) const;

    /**
     * @brief Checks if a point lies in the interior region (the region containing the focus).
     * This is true if d(P, F) < d(P, L).
     */
    bool isInside(const Vector<T, N>& P, T epsilon = T{1e-8}) const;

private:
    Vector<T, N> focus;
    Line<T, N> directrix;
    Vector<T, N> vertex;
    T p; // focal parameter
    Vector<T, N> e1, e2; // orthonormal basis
};
```

#### `Parabola2D<T>` Class
```cpp
template <Real T>
class Parabola2D : public Parabola<T, 2> {
public:
    /**
     * @brief Construct a 2D Parabola from a focus point and a directrix line.
     */
    Parabola2D(const Vector<T, 2>& focus, const Line<T, 2>& directrix)
        : Parabola<T, 2>(focus, directrix) {}
};
```

#### `DParabola<T, N>` Class
```cpp
template <Real T, std::size_t N>
class DParabola : public Parabola<T, N>, public DynamicObj {
public:
    DParabola(Point<T, N>* focus, DLine<T, N>* directrix);

    void update() override;

private:
    Point<T, N>* _focus;
    DLine<T, N>* _directrix;
};
```

#### `DParabola2D<T>` Class
```cpp
template <Real T>
class DParabola2D : public Parabola2D<T>, public DynamicObj {
public:
    DParabola2D(Point<T, 2>* focus, DLine<T, 2>* directrix);

    void update() override;

private:
    Point<T, 2>* _focus;
    DLine<T, 2>* _directrix;
};
```

---

## 3. Corner Cases & Validations

1.  **Focus Lies on Directrix:**
    *   *Static:* If the focus lies on the directrix (i.e. $p = \|F - V_p\| < \epsilon$), the parabola is degenerate. Throw `std::invalid_argument`.
    *   *Dynamic:* In `update()`, check if the focus lies on the directrix line. If so, set `exists_ = false` instead of throwing.
2.  **Point Not on Plane:**
    For boundary and containment checks in $N$-dimensions, verify that the query point $P$ lies on the plane spanned by $e_1$ and $e_2$ passing through the vertex. If not, return false.
3.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, check if both dependencies `_focus` and `_directrix` exist. If either does not exist, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/2-M/ParabolaTests.cpp`:
*   **Static Tests:**
    *   **Parabola Properties:** Construct a parabola and verify focus, directrix, vertex, and focal parameter.
    *   **Point Evaluation:** Generate points on the parabola using `getPoint(t)` and verify they satisfy $d(P, F) = d(P, L)$.
    *   **Boundary & Interior Checks:** Verify that the focus itself is inside, points on the directrix are outside, and points satisfying $d(P, F) < d(P, L)$ return true for `isInside`.
    *   **Degeneracy validation:** Verify that constructing a parabola with a focus on the directrix throws `std::invalid_argument`.
*   **Dynamic Tests:**
    *   Verify `DParabola2D` updates its vertex, directrix, and focal parameter when focus or directrix moves.
    *   Verify `exists()` returns false if either the focus point or directrix line does not exist.
    *   Verify `exists()` returns false if the focus point moves onto the directrix line.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add the static and dynamic `Parabola` and `Parabola2D` classes to the library.

Instructions:
1. Define the mathematical model and classes for static and dynamic `Parabola` and `Parabola2D`.
2. Create the file `include/GeometryLib/2-M/Parabola.hpp` containing `Parabola<T, N>`.
3. Create the file `include/GeometryLib/2-M/2D/Parabola2D.hpp` containing `Parabola2D<T>`.
4. Create the files `include/GeometryLib/2-M/dynamic/DParabola.hpp` and `include/GeometryLib/2-M/dynamic/DParabola2D.hpp` containing `DParabola<T, N>` and `DParabola2D<T>` respectively, inheriting from `DynamicObj`.
5. Ensure proper validations, specifically checking that the distance from the focus to the directrix is greater than a tolerance, and throwing `std::invalid_argument` for degenerate configurations in static cases, and setting `exists_ = false` in dynamic cases.
6. Plan comprehensive unit tests in a new test file `tests/2-M/ParabolaTests.cpp` to cover both static and dynamic configurations, edge cases, and arithmetic correctness.
```
