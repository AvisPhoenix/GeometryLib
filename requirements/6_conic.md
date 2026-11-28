# Requirement 6: 2D Conic Class and Builder from 5 Points

This document details the requirements and implementation details for a general 2D Conic section class and a builder that calculates the conic passing through 5 points in a plane.

---

## 1. Mathematical Background

A general conic section in a 2D plane is defined by the implicit quadratic equation:
$$A x^2 + B xy + C y^2 + D x + E y + F = 0$$
This equation contains 6 coefficients $\mathbf{c} = [A, B, C, D, E, F]^T$. Since the equation is homogeneous, we can scale the coefficients by any non-zero scalar, leaving 5 degrees of freedom. Therefore, 5 distinct points in a plane generally define a unique conic.

### Linear System Formulation
Given 5 points $P_i = (x_i, y_i)$ for $i = 1, \dots, 5$, each point must satisfy the equation:
$$A x_i^2 + B x_i y_i + C y_i^2 + D x_i + E y_i + F = 0$$
This yields a system of 5 homogeneous linear equations in 6 variables:
$$M \mathbf{c} = \mathbf{0}$$
where $M$ is a $5 \times 6$ matrix:
$$M = \begin{bmatrix}
x_1^2 & x_1 y_1 & y_1^2 & x_1 & y_1 & 1 \\
x_2^2 & x_2 y_2 & y_2^2 & x_2 & y_2 & 1 \\
x_3^2 & x_3 y_3 & y_3^2 & x_3 & y_3 & 1 \\
x_4^2 & x_4 y_4 & y_4^2 & x_4 & y_4 & 1 \\
x_5^2 & x_5 y_5 & y_5^2 & x_5 & y_5 & 1
\end{bmatrix}$$

### Solving via SVD
To find a non-trivial solution for $\mathbf{c}$, we compute the Singular Value Decomposition (SVD) of $M$:
$$M = U S V^T$$
The coefficients vector $\mathbf{c}$ is the column of $V$ corresponding to the smallest singular value in $S$.
If the 5 points are in general position (no 4 points are collinear), the rank of $M$ is 5, and the null space is 1-dimensional, providing a unique conic (up to scaling).

### Classification of the Conic
We can classify the conic section using the coefficients:
1.  Define the $3 \times 3$ symmetric matrix of the conic:
    $$A_{conic} = \begin{bmatrix}
    A & B/2 & D/2 \\
    B/2 & C & E/2 \\
    D/2 & E/2 & F
    \end{bmatrix}$$
2.  Define the determinant of the upper-left $2 \times 2$ submatrix:
    $$J = AC - \frac{B^2}{4}$$
3.  Let $\Delta = \det(A_{conic})$.
    *   **Degenerate Conic:** If $|\Delta| < \epsilon$, the conic is degenerate (intersecting lines, parallel lines, a single line, or a single point).
    *   **Non-degenerate Conic:** If $|\Delta| \ge \epsilon$:
        *   **Ellipse:** If $J > 0$ (and if $A=C$ and $B=0$, it is a Circle).
        *   **Parabola:** If $|J| < \epsilon$.
        *   **Hyperbola:** If $J < 0$.

---

## 2. API Design

The conic functionality should consist of:
1.  A core template class `Conic<T, N>` in `include/GeometryLib/2-M/Conic.hpp`.
2.  A specialized class `Conic2D<T>` in `include/GeometryLib/2-M/2D/Conic2D.hpp` which sets $N=2$.
3.  A builder helper in `include/GeometryLib/builders/ConicBuilder.hpp`.

### Target Locations
*   `Conic` class: `include/GeometryLib/2-M/Conic.hpp`
*   `Conic2D` class: `include/GeometryLib/2-M/2D/Conic2D.hpp`
*   `ConicBuilder`: `include/GeometryLib/builders/ConicBuilder.hpp`

### Method Signatures

#### `Conic<T, N>` Class
```cpp
template <Real T, std::size_t N>
class Conic {
public:
    enum class ConicType {
        Ellipse,
        Circle,
        Parabola,
        Hyperbola,
        Degenerate,
        Undefined
    };

    /**
     * @brief Construct a Conic from its 6 algebraic coefficients and a plane basis.
     */
    Conic(T A, T B, T C, T D, T E, T F, const Vector<T, N>& center, const Vector<T, N>& e1, const Vector<T, N>& e2);

    std::array<T, 6> getCoefficients() const;
    ConicType getType(T epsilon = T{1e-8}) const;
    
    /**
     * @brief Returns true if point lies on the conic curve within epsilon.
     */
    bool isOnConic(const Vector<T, N>& P, T epsilon = T{1e-6}) const;

private:
    T A, B, C, D, E, F;
    Vector<T, N> center;
    Vector<T, N> e1, e2; // plane basis
};
```

#### `Conic2D<T>` Class
```cpp
template <Real T>
class Conic2D : public Conic<T, 2> {
public:
    Conic2D(T A, T B, T C, T D, T E, T F)
        : Conic<T, 2>(A, B, C, D, E, F, Vector<T, 2>{0, 0}, Vector<T, 2>{1, 0}, Vector<T, 2>{0, 1}) {}
};
```

#### `DConic2D<T>` Class
```cpp
template <Real T>
class DConic2D : public Conic2D<T>, public DynamicObj {
public:
    DConic2D(const std::array<Point<T, 2>*, 5>& points);

    void update() override;

private:
    std::array<Point<T, 2>*, 5> _points;
};
```

#### `ConicBuilder` Functions
```cpp
/**
 * @brief Creates a Conic2D by solving the 5-point system using SVD.
 * @throws std::invalid_argument if the points are collinear or don't define a unique conic.
 */
template <Real T>
Conic2D<T> createConicFromFivePoints(const std::array<Vector<T, 2>, 5>& points, T epsilon = T{1e-12});
```

---

## 3. Corner Cases & Validations

1.  **Collinear Points:**
    *   *Static:* If 3 or more points are collinear, or if the points do not span a 2D plane, the matrix $M$ will have a rank less than 5. The solver will find a degenerate conic (e.g., parallel or intersecting lines), or the null space will have dimension $\ge 2$, meaning the conic is not unique. Throw `std::invalid_argument` if the rank of $M$ is less than 5.
    *   *Dynamic:* In `update()`, check if the rank of $M$ is less than 5. If so, set `exists_ = false` instead of throwing.
2.  **Point Not on Plane:**
    For N-dimensional boundary checks, verify that the query point $P$ lies on the plane spanned by $e_1$ and $e_2$ before evaluating the algebraic equation.
3.  **Dependency Existence:**
    *   *Dynamic:* In `update()`, check if all 5 dependency points in `_points` exist. If any do not exist, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/2-M/ConicTests.cpp`:
*   **Static Tests:**
    *   **Circle from 5 Points:** Feed 5 points from a known circle (e.g., center origin, radius 5) and verify the builder produces a circle ($A=C, B=0, D=E=0$).
    *   **Ellipse from 5 Points:** Feed 5 points from an ellipse and verify it is classified as `Ellipse`.
    *   **Hyperbola from 5 Points:** Feed 5 points from a hyperbola and verify it is classified as `Hyperbola`.
    *   **Parabola from 5 Points:** Feed 5 points from a parabola and verify it is classified as `Parabola`.
    *   **Degenerate cases:** Feed collinear points and verify that `std::invalid_argument` is thrown.
    *   **Evaluation:** Verify `isOnConic` returns true for all 5 input points.
*   **Dynamic Tests:**
    *   Verify `DConic2D` updates its coefficients and conic type classification dynamically when the 5 control points move.
    *   Verify `exists()` returns false if any of the 5 control points does not exist.
    *   Verify `exists()` returns false if the control points move into a collinear configuration.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add the static and dynamic `Conic` and `Conic2D` classes, along with the 5-point conic builder, to the library.

Instructions:
1. Define the algebraic representation of a conic section and its classification logic.
2. Integrate `SVDSolver` from `include/GeometryLib/solvers/SVDSolver.hpp` into the builder and the dynamic update function to solve the $5 \times 6$ system.
3. Create the file `include/GeometryLib/2-M/Conic.hpp` containing `Conic<T, N>`.
4. Create the file `include/GeometryLib/2-M/2D/Conic2D.hpp` containing `Conic2D<T>`.
5. Create the file `include/GeometryLib/2-M/dynamic/DConic2D.hpp` containing `DConic2D<T>` inheriting from `DynamicObj`.
6. Create the builder helper `createConicFromFivePoints` in `include/GeometryLib/builders/ConicBuilder.hpp`.
7. Ensure proper validations, such as checking that the matrix rank is at least 5 using SVD, and throw `std::invalid_argument` if a unique conic cannot be determined in static cases, and setting `exists_ = false` in dynamic cases.
8. Plan comprehensive unit tests in a new test file `tests/2-M/ConicTests.cpp` to verify both static and dynamic versions, classifications, and correctness of the SVD solver application.
```
