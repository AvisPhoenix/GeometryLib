# Requirement 15: Point Calculation from Two Points, a Plane, and an Angle

This document specifies the requirements, mathematical formulations, API designs, Doxygen documentation standards, corner-case validations, and comprehensive unit tests for calculating a new geometric point in $N$-dimensional Euclidean space given two points $A$ and $B$, an angle $\alpha$, and a supporting affine plane $\Pi$ (for $N = 2$, the plane is implicitly the 2D coordinate plane).

---

## 1. Mathematical Background

### 1.1 Geometric Overview
Given:
- A center (vertex) point $A \in \mathbb{R}^N$.
- A reference direction point $B \in \mathbb{R}^N$ ($B \neq A$).
- An angle $\alpha \in \mathbb{R}$ (specified in radians by default, or in degrees).
- A 2-manifold affine plane $\Pi \subset \mathbb{R}^N$ passing through $A$ and $B$, defined by an anchor origin $\mathbf{p}_0 \in \mathbb{R}^N$ and two linearly independent directional basis vectors $\mathbf{e}_1, \mathbf{e}_2 \in \mathbb{R}^N$ (`Plane<T, N>`). For $N = 2$, points $A$ and $B$ lie directly in the 2D Cartesian plane, and no external plane primitive is needed.

The objective is to compute a query point $P \in \mathbb{R}^N$ on the plane at distance $r = \|B - A\|_2$ from center $A$, oriented at angle $\alpha$ relative to the baseline direction vector $\overrightarrow{AB} = B - A$.

In the planar coordinate frame $(\mathbf{u}_1, \mathbf{u}_2)$ centered at $A$:
$$P = A + (r \cos \alpha) \mathbf{u}_1 + (r \sin \alpha) \mathbf{u}_2$$

```
               P = (r*cos(α), r*sin(α))
               *
              /|
             / |
          r /  |  r*sin(α)
           /   |
          / α  |
         A-----+----------> u1 (along B - A)
            r*cos(α)        B = (r, 0)
```

---

### 1.2 Radius and Primary Orthonormal Vector $\mathbf{u}_1$
1. Compute the displacement vector $\mathbf{v}$ from $A$ to $B$:
   $$\mathbf{v} = B - A$$
2. Compute the Euclidean norm $r = \|\mathbf{v}\|_2$:
   $$r = \sqrt{\mathbf{v} \cdot \mathbf{v}} = \sqrt{\sum_{i=0}^{N-1} (B_i - A_i)^2}$$
   - If $r < \epsilon$ (where $\epsilon > 0$ is the numerical tolerance), $A$ and $B$ are coincident; the baseline direction is degenerate and undefined.
3. Compute the normalized unit vector $\mathbf{u}_1$ along $\overrightarrow{AB}$:
   $$\mathbf{u}_1 = \frac{\mathbf{v}}{r} = \frac{B - A}{\|B - A\|_2}$$
   Note that $\|\mathbf{u}_1\|_2 = 1$.

---

### 1.3 Construction of the Positive Orthogonal Vector $\mathbf{u}_2$

To uniquely determine $P$ in the plane, we require an orthonormal planar frame $\{\mathbf{u}_1, \mathbf{u}_2\}$ such that:
1. $\mathbf{u}_2$ lies in the plane $\Pi$ (coplanar with $B - A$).
2. $\mathbf{u}_2$ is perpendicular to $\mathbf{u}_1$: $\mathbf{u}_1 \cdot \mathbf{u}_2 = 0$.
3. $\mathbf{u}_2$ is normalized: $\|\mathbf{u}_2\|_2 = 1$.
4. The ordered basis $(\mathbf{u}_1, \mathbf{u}_2)$ defines a positive (counterclockwise / right-handed) orientation consistent with the supporting plane's intrinsic orientation.

#### 1.3.1 Two-Dimensional Space ($N = 2$)
In the 2D Cartesian plane, the standard orientation is established counterclockwise (equivalent to an implicit normal $\hat{\mathbf{k}} = (0, 0, 1)^T$).
Given the unit vector $\mathbf{u}_1 = (u_{1,x}, u_{1,y})^T$:
The positive orthogonal vector $\mathbf{u}_2$ (rotated by $+90^\circ = +\frac{\pi}{2}$ radians counterclockwise) is:
$$\mathbf{u}_2 = \begin{pmatrix} -u_{1,y} \\ u_{1,x} \end{pmatrix}$$

**Properties:**
- $\mathbf{u}_1 \cdot \mathbf{u}_2 = u_{1,x}(-u_{1,y}) + u_{1,y}(u_{1,x}) = 0$.
- $\|\mathbf{u}_2\|_2 = \sqrt{(-u_{1,y})^2 + u_{1,x}^2} = \sqrt{u_{1,x}^2 + u_{1,y}^2} = 1$.
- 2D Cross product / Determinant:
  $$\det([\mathbf{u}_1, \mathbf{u}_2]) = u_{1,x} u_{1,x} - u_{1,y}(-u_{1,y}) = u_{1,x}^2 + u_{1,y}^2 = 1 > 0$$
  This unconditionally confirms the positive orientation.

#### 1.3.2 General $N$-Dimensional Space with Supporting Plane $\Pi$ ($N \ge 2$, $N \ge 3$)
In general $N$-dimensional space, the plane $\Pi$ is parameterized by directional basis vectors $\mathbf{e}_1, \mathbf{e}_2 \in \mathbb{R}^N$ (`plane.getBasisE1()` and `plane.getBasisE2()`). These basis vectors define the 2D tangent subspace of $\Pi$ and its positive orientation order $(\mathbf{e}_1, \mathbf{e}_2)$. Note that $\mathbf{e}_1$ and $\mathbf{e}_2$ are linearly independent but not necessarily orthogonal or unit-length.

To construct $\mathbf{u}_2$ using the existing plane basis $\{\mathbf{e}_1, \mathbf{e}_2\}$ while preserving orientation:

1. **Verify Coplanarity:**
   Verify that points $A$ and $B$ lie on plane $\Pi$ within numerical tolerance $\epsilon$:
   $$\operatorname{plane.isInside}(A, \epsilon) \land \operatorname{plane.isInside}(B, \epsilon)$$
   Equivalently, verify that displacement $\mathbf{v} = B - A$ lies in the linear span: $\operatorname{plane.isVectorInSpan}(\mathbf{v}, \epsilon)$.

2. **Orthonormalize Plane Intrinsic Basis:**
   Apply Gram-Schmidt orthogonalization to $\{\mathbf{e}_1, \mathbf{e}_2\}$ to obtain an oriented orthonormal reference frame $\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}$:
   $$\hat{\mathbf{e}}_1 = \frac{\mathbf{e}_1}{\|\mathbf{e}_1\|_2}$$
   $$\mathbf{w}_2 = \mathbf{e}_2 - (\mathbf{e}_2 \cdot \hat{\mathbf{e}}_1)\hat{\mathbf{e}}_1$$
   $$\hat{\mathbf{e}}_2 = \frac{\mathbf{w}_2}{\|\mathbf{w}_2\|_2}$$
   The pair $\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}$ forms an orthonormal basis for the plane with the exact orientation induced by $(\mathbf{e}_1, \mathbf{e}_2)$.

3. **Coordinate Projection of $\mathbf{u}_1$:**
   Since $\mathbf{u}_1$ lies in the plane and has unit norm, its coordinates in $\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}$ are:
   $$c_1 = \mathbf{u}_1 \cdot \hat{\mathbf{e}}_1$$
   $$c_2 = \mathbf{u}_1 \cdot \hat{\mathbf{e}}_2$$
   satisfying:
   $$\mathbf{u}_1 = c_1 \hat{\mathbf{e}}_1 + c_2 \hat{\mathbf{e}}_2, \quad c_1^2 + c_2^2 = 1$$

4. **Construction of Positive Orthogonal Vector $\mathbf{u}_2$:**
   The unique in-plane unit vector rotated by $+90^\circ$ relative to $\mathbf{u}_1$ that preserves orientation ($\det([\mathbf{u}_1, \mathbf{u}_2]_{\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}}) = +1$) is:
   $$\mathbf{u}_2 = -c_2 \hat{\mathbf{e}}_1 + c_1 \hat{\mathbf{e}}_2$$

**Verification:**
- **Orthogonality:**
  $$\mathbf{u}_1 \cdot \mathbf{u}_2 = (c_1 \hat{\mathbf{e}}_1 + c_2 \hat{\mathbf{e}}_2) \cdot (-c_2 \hat{\mathbf{e}}_1 + c_1 \hat{\mathbf{e}}_2) = -c_1 c_2 (\hat{\mathbf{e}}_1 \cdot \hat{\mathbf{e}}_1) + c_1 c_2 (\hat{\mathbf{e}}_2 \cdot \hat{\mathbf{e}}_2) = -c_1 c_2 + c_1 c_2 = 0$$
- **Norm:**
  $$\|\mathbf{u}_2\|_2 = \sqrt{(-c_2)^2 + c_1^2} = \sqrt{c_1^2 + c_2^2} = 1$$
- **Orientation Preserved:**
  The change-of-basis matrix from $\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}$ to $\{\mathbf{u}_1, \mathbf{u}_2\}$ has determinant:
  $$\det \begin{pmatrix} c_1 & -c_2 \\ c_2 & c_1 \end{pmatrix} = c_1^2 + c_2^2 = 1 > 0$$
- **Consistency with 2D:**
  For $N = 2$ with $\hat{\mathbf{e}}_1 = (1, 0)^T$ and $\hat{\mathbf{e}}_2 = (0, 1)^T$, this reduces identically to $\mathbf{u}_2 = (-u_{1,y}, u_{1,x})^T$.

#### 1.3.3 Three-Dimensional Cross Product Form ($N = 3$)
In $\mathbb{R}^3$, the oriented unit normal to the plane is:
$$\hat{\mathbf{n}} = \frac{\mathbf{e}_1 \times \mathbf{e}_2}{\|\mathbf{e}_1 \times \mathbf{e}_2\|_2}$$
The positive orthogonal vector $\mathbf{u}_2$ can alternatively be written as:
$$\mathbf{u}_2 = \hat{\mathbf{n}} \times \mathbf{u}_1$$
Since $\hat{\mathbf{n}} \perp \mathbf{u}_1$ and both are unit vectors, $\mathbf{u}_2$ is a unit vector perpendicular to $\mathbf{u}_1$ lying in the plane with $\mathbf{u}_1 \times \mathbf{u}_2 = \hat{\mathbf{n}}$. This is mathematically identical to the Gram-Schmidt coordinate projection formulation.

---

### 1.4 Point Calculation Formula
Given the center $A$, radius $r = \|B - A\|_2$, angle $\alpha$, and orthonormal basis vectors $\mathbf{u}_1, \mathbf{u}_2$:
$$P = A + (r \cos \alpha) \mathbf{u}_1 + (r \sin \alpha) \mathbf{u}_2$$

#### Invariance & Special Values:
- **Distance Invariance:**
  $$\|P - A\|_2 = \sqrt{(r \cos \alpha)^2 + (r \sin \alpha)^2} = r = \|B - A\|_2 \quad \forall \alpha \in \mathbb{R}$$
- **Zero angle ($\alpha = 0$):**
  $$P = A + r (1) \mathbf{u}_1 + r (0) \mathbf{u}_2 = A + r \frac{B - A}{r} = B$$
- **Right angle ($\alpha = \frac{\pi}{2}$ or $90^\circ$):**
  $$P = A + r \mathbf{u}_2$$
- **Straight angle ($\alpha = \pi$ or $180^\circ$):**
  $$P = A - r \mathbf{u}_1 = A - (B - A) = 2A - B \quad (\text{Central reflection of } B \text{ across } A)$$
- **Three-quarter angle ($\alpha = \frac{3\pi}{2}$ or $270^\circ$):**
  $$P = A - r \mathbf{u}_2$$
- **Full rotation ($\alpha = 2\pi$ or $360^\circ$):**
  $$P = B$$
- **Negative angles ($\alpha < 0$):**
  Evaluates in clockwise orientation, adhering to $\cos(-\alpha) = \cos(\alpha)$ and $\sin(-\alpha) = -\sin(\alpha)$.

---

## 2. API Design

The point calculation from two points, a plane, and an angle must be supported in both **static** builder functions and a **dynamic** reactive class.

### 2.1 Static Builder Functions

#### File Location
`include/GeometryLib/builders/Point.hpp`

#### Detail Helpers Location
`GeometryLib::detail` in `include/GeometryLib/builders/Point.hpp`

#### Doxygen & Function Signatures

```cpp
namespace GeometryLib {

namespace detail {

/**
 * @brief Computes an orthonormal basis frame {u1, u2} in 2D space where u1 is along B - A
 *        and u2 is the positive (+90 deg counterclockwise) orthogonal unit vector.
 * @tparam T Floating-point scalar type.
 * @param[in] A Center point.
 * @param[in] B Reference baseline point.
 * @param[out] u1 Unit vector along B - A.
 * @param[out] u2 Positive orthogonal unit vector (-u1.y, u1.x).
 * @param[in] epsilon Numerical tolerance for degenerate distance.
 * @return T Euclidean distance r = ||B - A||.
 * @throws std::invalid_argument If ||B - A|| < epsilon.
 */
template <Real T>
T computeOrthonormalFrame2D(const Vector<T, 2>& A, const Vector<T, 2>& B,
                            Vector<T, 2>& u1, Vector<T, 2>& u2,
                            T epsilon = T{1e-9});

/**
 * @brief Computes an orthonormal planar basis frame {u1, u2} embedded in N-D space along B - A
 *        and the in-plane positive orthogonal vector u2 derived from the supporting plane's basis.
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N >= 2).
 * @param[in] A Center point on plane.
 * @param[in] B Reference baseline point on plane.
 * @param[in] plane Supporting affine plane.
 * @param[out] u1 Unit vector along B - A.
 * @param[out] u2 Positive orthogonal unit vector in the plane.
 * @param[in] epsilon Numerical tolerance threshold.
 * @return T Euclidean distance r = ||B - A||.
 * @throws std::invalid_argument If ||B - A|| < epsilon.
 * @throws PointNotOnThePlaneException If A or B does not lie on the plane.
 */
template <Real T, std::size_t N>
T computeOrthonormalFrameND(const Vector<T, N>& A, const Vector<T, N>& B,
                            const Plane<T, N>& plane,
                            Vector<T, N>& u1, Vector<T, N>& u2,
                            T epsilon = T{1e-9});

} // namespace detail

/**
 * @brief Calculates a point in 2D space given a center point A, a baseline reference point B, and an angle.
 * @details Computes a point rotated by angle @p angle from vector \f$ B - A \f$ around center \f$ A \f$,
 *          at radius \f$ r = \|B - A\| \f$. In the local orthonormal frame \f$ \{\mathbf{u}_1, \mathbf{u}_2\} \f$
 *          where \f$ \mathbf{u}_1 = (B - A) / r \f$ and \f$ \mathbf{u}_2 = (-u_{1,y}, u_{1,x})^T \f$:
 *          \f[
 *              P = A + (r \cos \alpha) \mathbf{u}_1 + (r \sin \alpha) \mathbf{u}_2
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @param[in] A Center (pivot) point.
 * @param[in] B Reference point defining the zero-angle direction and radius.
 * @param[in] angle Rotation angle (radians by default, or degrees if @p inDegrees is true).
 * @param[in] inDegrees When @c true, treats @p angle as degrees; when @c false, as radians.
 * @param[in] epsilon Numerical tolerance for degenerate distance checks.
 * @return Vector<T, 2> The computed rotated point coordinates.
 * @throws std::invalid_argument If \f$ \|B - A\| < \epsilon \f$ (points are coincident).
 * @ingroup Builders
 */
template <Real T>
GeometryLib_API Vector<T, 2> pointFromAngle(
    const Vector<T, 2>& A,
    const Vector<T, 2>& B,
    T angle,
    bool inDegrees = false,
    T epsilon = T{1e-9}
);

/**
 * @brief Calculates a point on an N-dimensional affine plane given two points A, B and an angle.
 * @details Computes a point lying on the affine plane @p plane at distance \f$ r = \|B - A\| \f$ from \f$ A \f$,
 *          rotated by angle @p angle from the direction \f$ B - A \f$.
 *          Constructs an orthonormal planar basis \f$ \{\mathbf{u}_1, \mathbf{u}_2\} \f$ using \f$ \mathbf{u}_1 = (B - A) / r \f$
 *          and \f$ \mathbf{u}_2 \f$ derived from the plane's intrinsic basis \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$ via Gram-Schmidt:
 *          \f[
 *              P = A + (r \cos \alpha) \mathbf{u}_1 + (r \sin \alpha) \mathbf{u}_2
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
 * @param[in] A Center (pivot) point lying on @p plane.
 * @param[in] B Reference point lying on @p plane defining the zero-angle direction and radius.
 * @param[in] plane Supporting affine plane containing @p A and @p B.
 * @param[in] angle Rotation angle (radians by default, or degrees if @p inDegrees is true).
 * @param[in] inDegrees When @c true, treats @p angle as degrees; when @c false, as radians.
 * @param[in] epsilon Numerical tolerance for planarity and coincidence checks.
 * @return Vector<T, N> The computed rotated point coordinates on the plane.
 * @throws std::invalid_argument If \f$ \|B - A\| < \epsilon \f$ (points are coincident).
 * @throws PointNotOnThePlaneException If @p A or @p B does not lie on @p plane within @p epsilon.
 * @ingroup Builders
 */
template <Real T, std::size_t N>
GeometryLib_API Vector<T, N> pointFromAngle(
    const Vector<T, N>& A,
    const Vector<T, N>& B,
    const Plane<T, N>& plane,
    T angle,
    bool inDegrees = false,
    T epsilon = T{1e-9}
);

} // namespace GeometryLib
```

---

### 2.2 Dynamic Reactive Class

#### File Location
`include/GeometryLib/dynamic/DPointFromAngle.hpp`

#### Class Design
The dynamic class `DPointFromAngle<T, N>` inherits from `Point<T, N>` (which extends `DynamicObj` and `Vector<T, N>`). It registers upstream dependencies in `DependencyGraph` and automatically recomputes its position whenever $A$, $B$, the supporting plane, or the angle changes.

```cpp
namespace GeometryLib {

/**
 * @brief Dynamic reactive point evaluated from center point A, reference point B, plane, and angle.
 * @details Maintains a reactive point that rotates around center dynamic point \f$ A \f$ by angle \f$ \alpha \f$
 *          relative to reference point \f$ B \f$ within a supporting dynamic plane (or implicit 2D plane).
 *
 *          When dependencies change:
 *          - Validates existence of all upstream dependencies.
 *          - Validates that \f$ \|B - A\| \ge \epsilon \f$.
 *          - Validates that \f$ A \f$ and \f$ B \f$ lie on the supporting plane (for \f$ N \ge 3 \f$).
 *          - If valid, updates internal coordinates to \f$ P = A + (r \cos \alpha) \mathbf{u}_1 + (r \sin \alpha) \mathbf{u}_2 \f$
 *            and sets @c exists_ = true.
 *          - If invalid, sets @c exists_ = false.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DPointFromAngle : public Point<T, N> {
public:
    /**
     * @brief Constructs a dynamic point for 2D space (N = 2).
     * @param[in] A Pointer to center pivot point.
     * @param[in] B Pointer to reference baseline point.
     * @param[in] angle Pointer to rotation angle scalar.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    DPointFromAngle(Point<T, 2>* A, Point<T, 2>* B, const T* angle,
                    bool inDegrees = false, T epsilon = T{1e-9});

    /**
     * @brief Constructs a dynamic point with a dynamic number for 2D space (N = 2).
     * @param[in] A Pointer to center pivot point.
     * @param[in] B Pointer to reference baseline point.
     * @param[in] angle Pointer to dynamic angle number.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    DPointFromAngle(Point<T, 2>* A, Point<T, 2>* B, DNumber<T>* angle,
                    bool inDegrees = false, T epsilon = T{1e-9});

    /**
     * @brief Constructs a dynamic point on an affine plane in N-D space (N >= 2).
     * @param[in] A Pointer to center pivot point on the plane.
     * @param[in] B Pointer to reference baseline point on the plane.
     * @param[in] plane Pointer to dynamic supporting plane.
     * @param[in] angle Pointer to rotation angle scalar.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    DPointFromAngle(Point<T, N>* A, Point<T, N>* B, DPlaneObj<T, N>* plane,
                    const T* angle, bool inDegrees = false, T epsilon = T{1e-9});

    /**
     * @brief Constructs a dynamic point on an affine plane with a dynamic angle in N-D space (N >= 2).
     * @param[in] A Pointer to center pivot point on the plane.
     * @param[in] B Pointer to reference baseline point on the plane.
     * @param[in] plane Pointer to dynamic supporting plane.
     * @param[in] angle Pointer to dynamic angle number.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    DPointFromAngle(Point<T, N>* A, Point<T, N>* B, DPlaneObj<T, N>* plane,
                    DNumber<T>* angle, bool inDegrees = false, T epsilon = T{1e-9});

    /**
     * @brief Recomputes point coordinates from current dependency states.
     */
    void update() override;

    /**
     * @brief Sets whether the angle is interpreted in degrees.
     * @param[in] val @c true for degrees, @c false for radians.
     */
    void setInDegrees(bool val) { inDegrees_ = val; update(); }

    /**
     * @brief Checks whether the angle is interpreted in degrees.
     * @return @c true if degrees, @c false if radians.
     */
    bool isInDegrees() const { return inDegrees_; }

    virtual ~DPointFromAngle() = default;

private:
    Point<T, N>* _A = nullptr;
    Point<T, N>* _B = nullptr;
    DPlaneObj<T, N>* _plane = nullptr;
    const T* _rawAngle = nullptr;
    DNumber<T>* _dynAngle = nullptr;
    bool inDegrees_ = false;
    T epsilon_ = T{1e-9};
};

} // namespace GeometryLib
```

---

## 3. Corner Cases & Validations

1. **Coincident Center and Reference Points ($A = B$):**
   - Condition: $\|B - A\|_2^2 < \epsilon^2$.
   - *Static:* Throws `std::invalid_argument("Cannot calculate point from angle: reference point B coincides with center point A.")`.
   - *Dynamic:* `update()` evaluates condition and sets `exists_ = false`.

2. **Points Not on the Plane ($N \ge 3$):**
   - Condition: `!plane.isInside(A, epsilon)` or `!plane.isInside(B, epsilon)`.
   - *Static:* Throws `PointNotOnThePlaneException`.
   - *Dynamic:* `update()` checks `plane->isInside(*_A, epsilon_) && plane->isInside(*_B, epsilon_)`. If violated, sets `exists_ = false`.

3. **Degenerate Plane:**
   - Condition: Plane basis vectors $\mathbf{e}_1 \parallel \mathbf{e}_2$.
   - *Static:* Prevented by `Plane` constructor (throws `std::invalid_argument`).
   - *Dynamic:* If `_plane->exists()` evaluates to `false`, sets `exists_ = false`.

4. **Dynamic Dependency Lifecycle & Null Pointers:**
   - Constructors validate non-null pointers via `DynamicObj::nullValidate()`, throwing `std::invalid_argument`.
   - In `update()`, checks `_A->exists() && _B->exists()`. If `_plane` is present, checks `_plane->exists()`. If `_dynAngle` is present, checks `_dynAngle->exists()`.
   - If any dependency does not exist, sets `exists_ = false`.

5. **Angle Wrap-around & Large Values:**
   - Negative angles, large angles ($> 2\pi$ or $> 360^\circ$), and zero angles are valid and supported via standard `std::cos` and `std::sin`.
   - Degree conversion applies:
     $$\alpha_{\text{rad}} = \alpha_{\text{deg}} \cdot \frac{\pi}{180}$$

6. **Numerical Precision & Floating-Point Stability:**
   - Gram-Schmidt uses tolerance checks on $\|\mathbf{w}_2\|^2 < \epsilon^2$ to guard against near-collinear plane basis vectors.
   - Vector normalization uses safe checks against division by zero.

---

## 4. Testing Plan

### 4.1 Static Builder Unit Tests
File: `tests/builders/PointFromAngleTests.cpp`

| Test Group | Test Case Name | Description | Expected Output / Behavior |
|---|---|---|---|
| **2D Angles** | `ZeroAngle2D` | $A=(0,0), B=(2,0), \alpha=0$ | Result is exactly $B=(2, 0)$ |
| | `RightAngle2D_Radians` | $A=(0,0), B=(2,0), \alpha=\pi/2$ | Result is $(0, 2)$ |
| | `RightAngle2D_Degrees` | $A=(0,0), B=(2,0), \alpha=90^\circ, \text{inDegrees}=\text{true}$ | Result is $(0, 2)$ |
| | `StraightAngle2D` | $A=(1,1), B=(4,1), \alpha=\pi$ | Result is $2A - B = (-2, 1)$ |
| | `ReflexAngle2D_270` | $A=(0,0), B=(3,0), \alpha=3\pi/2$ or $270^\circ$ | Result is $(0, -3)$ |
| | `FullCircle2D` | $A=(2,3), B=(5,7), \alpha=2\pi$ or $360^\circ$ | Result equals $B=(5, 7)$ |
| | `NegativeAngle2D` | $A=(0,0), B=(1,0), \alpha=-\pi/2$ | Result is $(0, -1)$ |
| | `AcuteAngle2D_45Deg` | $A=(0,0), B=(2,0), \alpha=45^\circ$ | Result is $(\sqrt{2}, \sqrt{2})$ |
| | `AcuteAngle2D_60Deg` | $A=(0,0), B=(2,0), \alpha=60^\circ$ | Result is $(1, \sqrt{3})$ |
| | `DistanceInvariance2D` | Arbitrary $A, B$, arbitrary $\alpha \in [-4\pi, 4\pi]$ | Verify $\|P - A\|_2 == \|B - A\|_2$ within $10^{-9}$ |
| **Exceptions 2D** | `CoincidentPointsThrow` | $A=(3,4), B=(3,4)$ | Throws `std::invalid_argument` |
| **3D Plane (XY)** | `XYPlaneMatches2D` | $A=(1,2,0), B=(4,2,0)$, Plane: $z=0$, $\alpha=90^\circ$ | Result is $(1, 5, 0)$ |
| **3D Plane (XZ)** | `XZPlaneRotation` | $A=(0,0,0), B=(0,0,3)$, Plane: $y=0$, $\alpha=90^\circ$ | Result is $(-3, 0, 0)$ or $(3, 0, 0)$ based on plane orientation |
| **3D Arbitrary Plane**| `TiltedPlaneRotation` | Plane through $A, B$ with normal $(1, 1, 1)$, $\alpha \in \{0, 90^\circ, 180^\circ\}$ | Verify coplanarity, orthogonality, and distance invariance |
| **Non-ortho Basis** | `PlaneWithShearedBasis` | Plane with basis $e_1=(1,0,0), e_2=(1,1,0)$ | Proper Gram-Schmidt orthonormalization, correct rotated point |
| **Higher Dimension**| `FourDimensionalPlane`| $N = 4$, $A, B \in \mathbb{R}^4$, Plane in $\mathbb{R}^4$ | Correct rotation and norm preservation |
| **Exceptions 3D** | `PointANotOnPlane` | $A$ off plane, $B$ on plane | Throws `PointNotOnThePlaneException` |
| | `PointBNotOnPlane` | $A$ on plane, $B$ off plane | Throws `PointNotOnThePlaneException` |
| | `CoincidentPointsOnPlane` | $A = B$ lying on plane | Throws `std::invalid_argument` |

---

### 4.2 Dynamic Reactive Unit Tests
File: `tests/dynamic/DPointFromAngleTests.cpp`

| Test Case Name | Description | Verification Steps |
|---|---|---|
| `InitialEvaluation2D` | Construct `DPointFromAngle` with 2D points and angle | `exists() == true`, coordinates match static calculation |
| `UpdateOnPivotMove` | Shift center point $A$ by $\Delta = (2, 3)$ | Rotated point shifts correspondingly, radius preserved |
| `UpdateOnReferenceMove`| Move $B$ to double the distance $r$ | Rotated point updates to new radius and new direction |
| `UpdateOnAngleChange` | Change angle scalar pointer or `DNumber` from $0^\circ \to 90^\circ$ | Point rotates from $B$ to positive orthogonal position |
| `DegenerateCollapse` | Move $B$ to coincide with $A$ | `exists()` transitions to `false` |
| `DegenerateRecovery` | Move $B$ away from $A$ | `exists()` transitions back to `true`, valid coordinates |
| `ParentDisappearance` | Invalidate $A$ (`A.setExists(false)`) | `exists()` transitions to `false` |
| `NullPointersThrow` | Pass `nullptr` for $A, B, \text{plane}$, or $\text{angle}$ | Throws `std::invalid_argument` |
| `PlanarMove3D` | Move $A$ off the dynamic plane in 3D | `exists()` becomes `false` |

---

## 5. Doxygen Documentation Requirements

All new files, classes, methods, and functions must adhere to full Doxygen standards:
1. **File Headers:** Every header file must include `@file`, `@brief`, `@ingroup`, and the MPL 2.0 license header.
2. **Mathematical Formulas:** Use LaTeX markup:
   - Inline formulas: `\f$ ... \f$`
   - Block equations: `\f[ ... \f]`
3. **Parameter & Return Tags:** All inputs must be tagged with `@param[in]`, template parameters with `@tparam`, outputs with `@return`, and exceptions with `@throws`.
4. **Group Categorization:**
   - Static builders in `@ingroup Builders`.
   - Dynamic classes in `@ingroup DynamicObjects`.

---

## 6. Implementation Plan & Prompt

```markdown
Role: C++ Geometry Library Expert

Task: Implement static builder functions and a dynamic reactive point class to compute a point given two points, a plane, and an angle.

Step-by-Step Instructions:
1. Update `include/GeometryLib/builders/Point.hpp`:
   - Implement `detail::computeOrthonormalFrame2D` to calculate unit vector u1 along (B - A) and positive orthogonal vector u2 = (-u1.y, u1.x).
   - Implement `detail::computeOrthonormalFrameND` to validate planarity of A and B, orthonormalize plane basis {e1, e2} via Gram-Schmidt, project u1, and construct positive orthogonal vector u2.
   - Implement 2D overload `pointFromAngle(A, B, angle, inDegrees, epsilon)`.
   - Implement N-D overload `pointFromAngle(A, B, plane, angle, inDegrees, epsilon)`.
2. Create `include/GeometryLib/dynamic/DPointFromAngle.hpp`:
   - Define `DPointFromAngle<T, N>` inheriting from `Point<T, N>`.
   - Implement constructors for 2D and general N-D with plane, supporting raw scalar pointers and `DNumber<T>*`.
   - Register dependencies with `DependencyGraph`.
   - Implement `update()` method validating dependency existence, point coincidence, and plane containment.
3. Create comprehensive unit tests:
   - `tests/builders/PointFromAngleTests.cpp` for static builder coverage.
   - `tests/dynamic/DPointFromAngleTests.cpp` for dynamic reactive coverage.
4. Add test targets to CMake and verify all tests pass cleanly.
```
