# Requirement 3: 2D Ellipse Class and Builder

This document details the requirements and implementation details for a 2D Ellipse class and its builder in $N$-dimensions.

---

## 1. Mathematical Background

An ellipse is defined as the locus of points $P$ in a plane such that the sum of the distances from $P$ to two fixed points $F_1$ and $F_2$ (the foci) is constant.
$$d(P, F_1) + d(P, F_2) = 2a$$
where:
*   $F_1, F_2 \in \mathbb{R}^N$ are the focal points (foci).
*   $2a \in \mathbb{R}$ is the constant sum of distances (major axis length), with $a > 0$.
*   $2c = \|F_2 - F_1\|$ is the distance between the foci.
*   For a valid non-degenerate ellipse, we must have $2a > 2c$. If $2a < 2c$, no real ellipse can be formed. If $2a = 2c$, the ellipse degenerates into the line segment connecting $F_1$ and $F_2$.

### Geometric Parameters
*   **Center:** $C = \frac{F_1 + F_2}{2}$
*   **Semi-major axis length:** $a$
*   **Linear eccentricity:** $c = \frac{\|F_2 - F_1\|}{2}$
*   **Semi-minor axis length:** $b = \sqrt{a^2 - c^2}$
*   **Eccentricity:** $e = \frac{c}{a}$ ($0 \le e < 1$)

### Parametric Equation in Plane
To represent the ellipse in $N$-dimensions, we define a 2D plane embedded in $\mathbb{R}^N$ using two orthonormal basis vectors $e_1, e_2 \in \mathbb{R}^N$.
*   $e_1$ is directed along the major axis (from $F_1$ to $F_2$):
    $$e_1 = \frac{F_2 - F_1}{\|F_2 - F_1\|} \quad (\text{if } F_1 \neq F_2)$$
    If $F_1 = F_2$ (a circle), $e_1$ and $e_2$ are arbitrary orthonormal vectors perpendicular to each other in the plane.
*   $e_2$ is perpendicular to $e_1$ in the plane.
A point on the ellipse parameterized by angle $\theta \in [0, 2\pi)$ is:
$$P(\theta) = C + a \cos(\theta) e_1 + b \sin(\theta) e_2$$

---

## 2. API Design

The ellipse functionality should consist of:
1.  A core template class `Ellipse<T, N>` in `include/GeometryLib/2-M/Ellipse.hpp`.
2.  A specialized class `Ellipse2D<T>` in `include/GeometryLib/2-M/2D/Ellipse2D.hpp` which sets $N=2$.
3.  A builder helper in `include/GeometryLib/builders/EllipseBuilder.hpp` or as a static builder method/constructor.

### Target Locations
*   `Ellipse` class: `include/GeometryLib/2-M/Ellipse.hpp`
*   `Ellipse2D` class: `include/GeometryLib/2-M/2D/Ellipse2D.hpp`
*   `EllipseBuilder`: `include/GeometryLib/builders/EllipseBuilder.hpp`

### Method Signatures

#### `Ellipse<T, N>` Class
```cpp
template <Real T, std::size_t N>
class Ellipse {
public:
    /**
     * @brief Construct an Ellipse from two foci, a constant sum of distances, and the plane basis vectors.
     */
    Ellipse(const Vector<T, N>& f1, const Vector<T, N>& f2, T sumDistance, const Vector<T, N>& e1, const Vector<T, N>& e2);

    Vector<T, N> getCenter() const;
    std::pair<Vector<T, N>, Vector<T, N>> getFoci() const;
    T getConstantSum() const { return T{2} * a; }
    T getSemiMajorAxis() const { return a; }
    T getSemiMinorAxis() const { return b; }
    T getEccentricity() const;
    
    Vector<T, N> getPoint(T theta) const;
    
    bool isInside(const Vector<T, N>& P, T epsilon = T{1e-8}) const;
    bool contains(const Vector<T, N>& P, T epsilon = T{1e-8}) const;
    bool isOnPerimeter(const Vector<T, N>& P, T epsilon = T{1e-8}) const;
    
    T getArea() const;
    
    /**
     * @brief Computes the perimeter using Ramanujan's second approximation.
     */
    T getPerimeter() const;
    T getLength() const { return getPerimeter(); }

private:
    Vector<T, N> f1, f2;
    T a; // semi-major axis
    T b; // semi-minor axis
    Vector<T, N> e1, e2; // orthonormal basis spanning the plane
};
```

##### `Ellipse2D<T>` Class
```cpp
template <Real T>
class Ellipse2D : public Ellipse<T, 2> {
public:
    /**
     * @brief Construct a 2D Ellipse from two foci and constant sum.
     * Plane basis e1 and e2 are automatically calculated.
     */
    Ellipse2D(const Vector<T, 2>& f1, const Vector<T, 2>& f2, T sumDistance);
};
```

#### `DEllipse<T, N>` Class
```cpp
template <Real T, std::size_t N>
class DEllipse : public Ellipse<T, N>, public DynamicObj {
public:
    DEllipse(Point<T, N>* f1, Point<T, N>* f2, DNumber<T>* sumDistance, Point<T, N>* planePoint = nullptr);

    void update() override;

private:
    Point<T, N>* _f1;
    Point<T, N>* _f2;
    DNumber<T>* _sumDistance;
    Point<T, N>* _planePoint; // Optional point to define the plane for N > 2
};
```

#### `DEllipse2D<T>` Class
```cpp
template <Real T>
class DEllipse2D : public Ellipse2D<T>, public DynamicObj {
public:
    DEllipse2D(Point<T, 2>* f1, Point<T, 2>* f2, DNumber<T>* sumDistance);

    void update() override;

private:
    Point<T, 2>* _f1;
    Point<T, 2>* _f2;
    DNumber<T>* _sumDistance;
};
```

#### `EllipseBuilder` Functions
```cpp
/**
 * @brief Creates an Ellipse given two foci and a third point lying on the ellipse.
 */
template <Real T, std::size_t N>
Ellipse<T, N> createEllipseFromThreePoints(const Vector<T, N>& f1, const Vector<T, N>& f2, const Vector<T, N>& pOnEllipse);
```

---

## 3. Corner Cases & Validations

1.  **Invalid Foci and Constant Sum ($2a \le \|F_2 - F_1\|$):**
    *   *Static:* If the constant sum of distances is less than or equal to the distance between the foci, throw `std::invalid_argument`.
    *   *Dynamic:* In `update()`, check if the condition holds. If not, set `exists_ = false` instead of throwing.
2.  **Coincident Foci ($F_1 = F_2$):**
    The ellipse represents a circle. The semi-major and semi-minor axes are equal ($a = b$). In $N$-dimensions, default basis vectors $e_1, e_2$ must be provided or generated.
3.  **Collinear Points in Builder:**
    When building from three points, if $P$ lies on the line segment $F_1 F_2$, the ellipse is degenerate (a line segment). Throw `std::invalid_argument` or `ItIsALineException`.
4.  **Point Not on Plane:**
    For containment and boundary checks in $N$-dimensions, verify that the query point $P$ lies on the plane spanned by $e_1$ and $e_2$ passing through the center. If not, return false (or throw `PointNotOnThePlaneException`).
5.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, check if all non-null dependency pointers (e.g. `_f1`, `_f2`, `_sumDistance`, `_planePoint`) exist. If any do not exist, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/2-M/EllipseTests.cpp`:
*   **Static Tests:**
    *   **Standard Ellipse Properties:** Construct a standard 2D ellipse and verify center, semi-axes, area, and perimeter.
    *   **Containment:** Check points inside, on perimeter, and outside.
    *   **Boundary checks:** Verify points on vertices $(C \pm a e_1)$ and co-vertices $(C \pm b e_2)$ are recognized as on the perimeter.
    *   **Builder validation:** Verify the builder correctly computes the sum of distances and creates the ellipse.
    *   **Exception testing:** Verify exceptions are thrown for $2a < \|F_2 - F_1\|$ and when builder points are collinear.
    *   **Circle equivalence:** Verify that when $F_1 = F_2$, the ellipse behaves exactly like a circle of radius $a$.
*   **Dynamic Tests:**
    *   Verify `DEllipse2D` updates its center, semi-axes, and area when focal points or constant sum change.
    *   Verify `exists()` returns false if any focal point or the constant sum object does not exist.
    *   Verify `exists()` returns false if the constant sum is changed to be less than the distance between the foci.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add the static and dynamic `Ellipse` and `Ellipse2D` classes, along with their builder functions, to the library.

Instructions:
1. Define the mathematical model and classes for static and dynamic `Ellipse` and `Ellipse2D`.
2. Create the file `include/GeometryLib/2-M/Ellipse.hpp` containing `Ellipse<T, N>`.
3. Create the file `include/GeometryLib/2-M/2D/Ellipse2D.hpp` containing `Ellipse2D<T>`.
4. Create the files `include/GeometryLib/2-M/dynamic/DEllipse.hpp` and `include/GeometryLib/2-M/dynamic/DEllipse2D.hpp` containing `DEllipse<T, N>` and `DEllipse2D<T>` respectively, inheriting from `DynamicObj`.
5. Create the builder helper `createEllipseFromThreePoints` in `include/GeometryLib/builders/EllipseBuilder.hpp`.
6. Ensure proper validations, such as checking $2a > \|F_2 - F_1\|$, throwing `std::invalid_argument` for degenerate static cases, and setting `exists_ = false` for dynamic cases.
7. Plan comprehensive unit tests in a new test file `tests/2-M/EllipseTests.cpp` to cover both static and dynamic configurations, edge cases, and arithmetic correctness.
```
