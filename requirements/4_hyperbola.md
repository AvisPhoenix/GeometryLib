# Requirement 4: 2D Hyperbola Class and Builder

This document details the requirements and implementation details for a 2D Hyperbola class and its builder in $N$-dimensions.

---

## 1. Mathematical Background

A hyperbola is defined as the locus of points $P$ in a plane such that the absolute difference of the distances from $P$ to two fixed points $F_1, F_2$ (the foci) is constant.
$$|d(P, F_1) - d(P, F_2)| = 2a$$
where:
*   $F_1, F_2 \in \mathbb{R}^N$ are the foci (focal points), with $F_1 \neq F_2$.
*   $2a \in \mathbb{R}$ is the constant difference of distances (transverse/real axis length), with $a > 0$.
*   $2c = \|F_2 - F_1\|$ is the distance between the foci.
*   For a valid non-degenerate hyperbola, we must have $2a < 2c$ (or $a < c$). If $2a > 2c$, no real hyperbola can be formed. If $2a = 2c$, the hyperbola degenerates into two rays along the line through $F_1, F_2$ starting at $F_1, F_2$ pointing outward.

A hyperbola consists of two separate, symmetric curves called **branches**:
*   **Branch 1 (closer to $F_1$):** $d(P, F_2) - d(P, F_1) = 2a$
*   **Branch 2 (closer to $F_2$):** $d(P, F_1) - d(P, F_2) = 2a$

### Geometric Parameters
*   **Center:** $C = \frac{F_1 + F_2}{2}$
*   **Semi-major (real) axis length:** $a$
*   **Linear eccentricity:** $c = \frac{\|F_2 - F_1\|}{2}$
*   **Semi-minor (imaginary) axis length:** $b = \sqrt{c^2 - a^2}$
*   **Eccentricity:** $e = \frac{c}{a}$ ($e > 1$)
*   **Asymptotes:** The hyperbola approaches two asymptotes passing through the center $C$, defined in the local coordinate system by $y = \pm \frac{b}{a} x$.

### Parametric Equation in Plane
Using two orthonormal basis vectors $e_1, e_2 \in \mathbb{R}^N$ where $e_1$ is directed along the focal axis (from $F_1$ to $F_2$):
$$e_1 = \frac{F_2 - F_1}{\|F_2 - F_1\|}$$
and $e_2$ is perpendicular to $e_1$ in the plane.
The parametric equation using the hyperbolic parameter $t \in \mathbb{R}$ is:
*   **Branch 1 (negative/left branch):**
    $$P_1(t) = C - a \cosh(t) e_1 + b \sinh(t) e_2$$
*   **Branch 2 (positive/right branch):**
    $$P_2(t) = C + a \cosh(t) e_1 + b \sinh(t) e_2$$

---

## 2. API Design

The hyperbola functionality should consist of:
1.  A core template class `Hyperbola<T, N>` in `include/GeometryLib/2-M/Hyperbola.hpp`.
2.  A specialized class `Hyperbola2D<T>` in `include/GeometryLib/2-M/2D/Hyperbola2D.hpp` which sets $N=2$.
3.  A builder helper in `include/GeometryLib/builders/HyperbolaBuilder.hpp` or as a static builder method/constructor.

### Target Locations
*   `Hyperbola` class: `include/GeometryLib/2-M/Hyperbola.hpp`
*   `Hyperbola2D` class: `include/GeometryLib/2-M/2D/Hyperbola2D.hpp`
*   `HyperbolaBuilder`: `include/GeometryLib/builders/HyperbolaBuilder.hpp`

### Method Signatures

#### `Hyperbola<T, N>` Class
```cpp
template <Real T, std::size_t N>
class Hyperbola {
public:
    enum class Branch {
        Branch1, // Closer to F1
        Branch2  // Closer to F2
    };

    /**
     * @brief Construct a Hyperbola from two foci, a constant distance difference, and plane basis vectors.
     */
    Hyperbola(const Vector<T, N>& f1, const Vector<T, N>& f2, T diffDistance, const Vector<T, N>& e1, const Vector<T, N>& e2);

    Vector<T, N> getCenter() const;
    std::pair<Vector<T, N>, Vector<T, N>> getFoci() const;
    T getConstantDiff() const { return T{2} * a; }
    T getSemiMajorAxis() const { return a; }
    T getSemiMinorAxis() const { return b; }
    T getEccentricity() const;
    
    /**
     * @brief Get point on the specified branch for parameter t.
     */
    Vector<T, N> getPoint(T t, Branch branch) const;
    
    /**
     * @brief Returns true if the point lies on the hyperbola branches.
     */
    bool isOnHyperbola(const Vector<T, N>& P, T epsilon = T{1e-8}) const;

    /**
     * @brief Checks if a point lies in the interior regions (the regions containing the foci).
     * This is true if |d(P, F1) - d(P, F2)| > 2a.
     */
    bool isInside(const Vector<T, N>& P, T epsilon = T{1e-8}) const;

private:
    Vector<T, N> f1, f2;
    T a; // semi-major axis
    T b; // semi-minor axis
    Vector<T, N> e1, e2; // orthonormal basis spanning the plane
};
```

#### `Hyperbola2D<T>` Class
```cpp
template <Real T>
class Hyperbola2D : public Hyperbola<T, 2> {
public:
    /**
     * @brief Construct a 2D Hyperbola from two foci and constant difference.
     * Plane basis e1 and e2 are automatically calculated.
     */
    Hyperbola2D(const Vector<T, 2>& f1, const Vector<T, 2>& f2, T diffDistance);
};
```

#### `DHyperbola<T, N>` Class
```cpp
template <Real T, std::size_t N>
class DHyperbola : public Hyperbola<T, N>, public DynamicObj {
public:
    DHyperbola(Point<T, N>* f1, Point<T, N>* f2, DNumber<T>* diffDistance, Point<T, N>* planePoint = nullptr);

    void update() override;

private:
    Point<T, N>* _f1;
    Point<T, N>* _f2;
    DNumber<T>* _diffDistance;
    Point<T, N>* _planePoint; // Optional point to define the plane for N > 2
};
```

#### `DHyperbola2D<T>` Class
```cpp
template <Real T>
class DHyperbola2D : public Hyperbola2D<T>, public DynamicObj {
public:
    DHyperbola2D(Point<T, 2>* f1, Point<T, 2>* f2, DNumber<T>* diffDistance);

    void update() override;

private:
    Point<T, 2>* _f1;
    Point<T, 2>* _f2;
    DNumber<T>* _diffDistance;
};
```

#### `HyperbolaBuilder` Functions
```cpp
/**
 * @brief Creates a Hyperbola given two foci and a third point lying on the hyperbola.
 */
template <Real T, std::size_t N>
Hyperbola<T, N> createHyperbolaFromThreePoints(const Vector<T, N>& f1, const Vector<T, N>& f2, const Vector<T, N>& pOnHyperbola);
```

---

## 3. Corner Cases & Validations

1.  **Coincident Foci ($F_1 = F_2$):**
    *   *Static:* Throw `std::invalid_argument` because $c = 0$, violating $a < c$.
    *   *Dynamic:* In `update()`, check if $\|F_2 - F_1\| < \epsilon$. If so, set `exists_ = false`.
2.  **Invalid Constant Difference ($2a \ge \|F_2 - F_1\|$):**
    *   *Static:* If the constant difference of distances is greater than or equal to the distance between the foci, throw `std::invalid_argument`.
    *   *Dynamic:* In `update()`, check if the condition holds. If so, set `exists_ = false`.
3.  **Collinear Points in Builder:**
    If the third point $P$ is collinear with $F_1, F_2$ and lies between them, or if $P$ is collinear but outside $F_1 F_2$, throw `std::invalid_argument`.
4.  **Point Not on Plane:**
    For boundary and containment checks in $N$-dimensions, verify that the query point $P$ lies on the plane spanned by $e_1$ and $e_2$ passing through the center. If not, return false (or throw `PointNotOnThePlaneException`).
5.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, check if all non-null dependency pointers (e.g. `_f1`, `_f2`, `_diffDistance`, `_planePoint`) exist. If any do not exist, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/2-M/HyperbolaTests.cpp`:
*   **Static Tests:**
    *   **Standard Hyperbola Properties:** Construct a standard 2D hyperbola and verify center, semi-axes, eccentricity, and asymptotes.
    *   **Point Evaluation:** Generate points on both branches and verify they satisfy the hyperbola equation $|d(P, F_1) - d(P, F_2)| = 2a$.
    *   **Containment/Regions:** Verify that points in the regions containing the foci return true for `isInside`, and points in the central region containing the center return false.
    *   **Builder validation:** Verify the builder correctly computes the distance difference and creates the hyperbola.
    *   **Exception testing:** Verify exceptions are thrown for $F_1 = F_2$, $2a \ge \|F_2 - F_1\|$, and degenerate collinear configurations.
*   **Dynamic Tests:**
    *   Verify `DHyperbola2D` updates its center, semi-axes, and asymptotes when focal points or constant difference change.
    *   Verify `exists()` returns false if any focal point or the constant difference object does not exist.
    *   Verify `exists()` returns false if the constant difference is changed to be greater than or equal to the distance between the foci, or if the foci coincide.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add the static and dynamic `Hyperbola` and `Hyperbola2D` classes, along with their builder functions, to the library.

Instructions:
1. Define the mathematical model and classes for static and dynamic `Hyperbola` and `Hyperbola2D`.
2. Create the file `include/GeometryLib/2-M/Hyperbola.hpp` containing `Hyperbola<T, N>`.
3. Create the file `include/GeometryLib/2-M/2D/Hyperbola2D.hpp` containing `Hyperbola2D<T>`.
4. Create the files `include/GeometryLib/2-M/dynamic/DHyperbola.hpp` and `include/GeometryLib/2-M/dynamic/DHyperbola2D.hpp` containing `DHyperbola<T, N>` and `DHyperbola2D<T>` respectively, inheriting from `DynamicObj`.
5. Create the builder helper `createHyperbolaFromThreePoints` in `include/GeometryLib/builders/HyperbolaBuilder.hpp`.
6. Ensure proper validations, such as checking $F_1 \neq F_2$ and $2a < \|F_2 - F_1\|$, throwing `std::invalid_argument` for degenerate static cases, and setting `exists_ = false` for dynamic cases.
7. Plan comprehensive unit tests in a new test file `tests/2-M/HyperbolaTests.cpp` to cover both static and dynamic configurations, edge cases, and arithmetic correctness.
```
