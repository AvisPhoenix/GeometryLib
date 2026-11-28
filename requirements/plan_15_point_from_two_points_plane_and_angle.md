# Implementation Plan: Point from Two Points, a Plane, and an Angle (Requirement 15)

> [!NOTE]
> This plan details the complete implementation of **static builder functions** and the **dynamic reactive `DPointFromAngle<T, N>` class** for computing a point given two points, an angle, and a supporting affine plane (or implicit 2D plane). It adheres to project architecture, SOLID principles, the 5-lines rule, and full Doxygen documentation standards.

---

## 1. Architectural Overview

```mermaid
graph TD
    subgraph Core & Builders
        P["Vector&lt;T, N&gt;"] --> BA["detail::computeOrthonormalFrame2D<br/>detail::computeOrthonormalFrameND"]
        PL["Plane&lt;T, N&gt;"] --> BA
        BA --> SF2["pointFromAngle() (2D)<br/>(Point.hpp)"]
        BA --> SFN["pointFromAngle() (N-D + Plane)<br/>(Point.hpp)"]
    end

    subgraph Dynamic Framework
        DO["DynamicObj"] --> DP["Point&lt;T, N&gt;"]
        DP --> DPA["DPointFromAngle&lt;T, N&gt;<br/>(DPointFromAngle.hpp)"]
        DG["DependencyGraph"] -.-> DPA
        DPL["DPlaneObj&lt;T, N&gt;"] -.-> DPA
        DN["DNumber&lt;T&gt;"] -.-> DPA
        BA --> DPA
    end

    subgraph Tests
        SF2 --> T1["PointFromAngleTests.cpp<br/>(static tests)"]
        SFN --> T1
        DPA --> T2["DPointFromAngleTests.cpp<br/>(dynamic tests)"]
    end
```

### Files to Create / Modify

| Action | File | Purpose |
|---|---|---|
| **Modify** | [`include/GeometryLib/builders/Point.hpp`](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp) | Add static `pointFromAngle()` overloads (2D & $N$-D with Plane) and `detail::` frame helpers |
| **Create** | `include/GeometryLib/dynamic/DPointFromAngle.hpp` | New `DPointFromAngle<T, N>` reactive class |
| **Create** | `tests/builders/PointFromAngleTests.cpp` | Comprehensive unit tests for static functions |
| **Create** | `tests/dynamic/DPointFromAngleTests.cpp` | Reactive dependency & lifecycle unit tests |
| **Modify** | [`CMakeLists.txt`](file:///home/deck/Documents/dev/CPP/GeometryLib/CMakeLists.txt) | Register new test sources |

---

## 2. Phase 1: Static Builder Functions

### Step 1.1 — Add 2D Orthonormal Frame Helper (`detail::computeOrthonormalFrame2D`)
**File:** [`include/GeometryLib/builders/Point.hpp`](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

Calculates unit vector $\mathbf{u}_1 = \frac{B - A}{\|B - A\|}$ and positive orthogonal unit vector $\mathbf{u}_2 = (-u_{1,y}, u_{1,x})^T$.

```cpp
template <Real T>
T computeOrthonormalFrame2D(const Vector<T, 2>& A, const Vector<T, 2>& B,
                            Vector<T, 2>& u1, Vector<T, 2>& u2,
                            T epsilon = T{1e-9}) {
    Vector<T, 2> v = B - A;
    T r = static_cast<T>(v.norm2());
    if (r < epsilon) {
        throw std::invalid_argument("Cannot calculate point from angle: reference point B coincides with center point A.");
    }
    u1 = v / r;
    u2 = Vector<T, 2>{ -u1[1], u1[0] };
    return r;
}
```

---

### Step 1.2 — Add Plane Orthonormalization Helper (`detail::computePlaneBasisOrthonormal`)
**File:** [`include/GeometryLib/builders/Point.hpp`](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

Applies Gram-Schmidt to the plane's basis vectors $\mathbf{e}_1, \mathbf{e}_2$ to extract an oriented orthonormal reference frame $\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}$.

```cpp
template <Real T, std::size_t N>
void computePlaneBasisOrthonormal(const Plane<T, N>& plane,
                                  Vector<T, N>& e1_hat, Vector<T, N>& e2_hat,
                                  T epsilon = T{1e-9}) {
    e1_hat = plane.getBasisE1();
    T len1 = static_cast<T>(e1_hat.norm2());
    if (len1 < epsilon) throw std::invalid_argument("Plane basis vector e1 is degenerate.");
    e1_hat = e1_hat / len1;

    Vector<T, N> e2 = plane.getBasisE2();
    Vector<T, N> w2 = e2 - e1_hat * (e2 * e1_hat);
    T len2 = static_cast<T>(w2.norm2());
    if (len2 < epsilon) throw std::invalid_argument("Plane basis vectors are collinear.");
    e2_hat = w2 / len2;
}
```

---

### Step 1.3 — Add $N$-D Orthonormal Frame Helper (`detail::computeOrthonormalFrameND`)
**File:** [`include/GeometryLib/builders/Point.hpp`](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

Validates that $A$ and $B$ lie on `plane`, calculates $\mathbf{u}_1 = \frac{B - A}{\|B - A\|}$, projects onto $\{\hat{\mathbf{e}}_1, \hat{\mathbf{e}}_2\}$, and computes the positive in-plane orthogonal vector $\mathbf{u}_2 = -c_2 \hat{\mathbf{e}}_1 + c_1 \hat{\mathbf{e}}_2$.

```cpp
template <Real T, std::size_t N>
T computeOrthonormalFrameND(const Vector<T, N>& A, const Vector<T, N>& B,
                            const Plane<T, N>& plane,
                            Vector<T, N>& u1, Vector<T, N>& u2,
                            T epsilon = T{1e-9}) {
    if (!plane.isInside(A, epsilon) || !plane.isInside(B, epsilon)) {
        throw PointNotOnThePlaneException();
    }
    Vector<T, N> v = B - A;
    T r = static_cast<T>(v.norm2());
    if (r < epsilon) {
        throw std::invalid_argument("Cannot calculate point from angle: reference point B coincides with center point A.");
    }
    u1 = v / r;

    Vector<T, N> e1_hat, e2_hat;
    computePlaneBasisOrthonormal(plane, e1_hat, e2_hat, epsilon);

    T c1 = u1 * e1_hat;
    T c2 = u1 * e2_hat;
    u2 = (e2_hat * c1) - (e1_hat * c2);
    return r;
}
```

---

### Step 1.4 — Implement Public Static 2D `pointFromAngle`
**File:** [`include/GeometryLib/builders/Point.hpp`](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib`

```cpp
/**
 * @brief Calculates a point in 2D space given a center point A, a baseline reference point B, and an angle.
 * @details Evaluates \f$ P = A + (r \cos \alpha)\mathbf{u}_1 + (r \sin \alpha)\mathbf{u}_2 \f$ where \f$ r = \|B - A\| \f$,
 *          \f$ \mathbf{u}_1 = (B - A) / r \f$, and \f$ \mathbf{u}_2 = (-u_{1,y}, u_{1,x})^T \f$.
 * @tparam T Arithmetic scalar conforming to @ref Real.
 * @param[in] A Center (pivot) point.
 * @param[in] B Reference point defining the baseline direction and radius.
 * @param[in] angle Rotation angle (radians by default, degrees if @p inDegrees is true).
 * @param[in] inDegrees If @c true, converts @p angle from degrees to radians.
 * @param[in] epsilon Numerical tolerance for degenerate distance.
 * @return Vector<T, 2> The computed rotated point coordinates.
 * @throws std::invalid_argument If \f$ \|B - A\| < \epsilon \f$.
 * @ingroup Builders
 */
template <Real T>
GeometryLib_API Vector<T, 2> pointFromAngle(
    const Vector<T, 2>& A,
    const Vector<T, 2>& B,
    T angle,
    bool inDegrees = false,
    T epsilon = T{1e-9}) {
    Vector<T, 2> u1, u2;
    T r = detail::computeOrthonormalFrame2D(A, B, u1, u2, epsilon);
    T rad = inDegrees ? (angle * static_cast<T>(M_PI / 180.0)) : angle;
    return A + u1 * (r * std::cos(rad)) + u2 * (r * std::sin(rad));
}
```

---

### Step 1.5 — Implement Public Static $N$-D `pointFromAngle`
**File:** [`include/GeometryLib/builders/Point.hpp`](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib`

```cpp
/**
 * @brief Calculates a point on an affine plane in N-D space given center point A, reference point B, and an angle.
 * @details Evaluates \f$ P = A + (r \cos \alpha)\mathbf{u}_1 + (r \sin \alpha)\mathbf{u}_2 \f$ on the given @p plane.
 * @tparam T Arithmetic scalar conforming to @ref Real.
 * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
 * @param[in] A Center point lying on @p plane.
 * @param[in] B Reference point lying on @p plane.
 * @param[in] plane Supporting affine plane.
 * @param[in] angle Rotation angle (radians or degrees).
 * @param[in] inDegrees If @c true, converts @p angle from degrees to radians.
 * @param[in] epsilon Numerical tolerance for planarity and coincidence checks.
 * @return Vector<T, N> The computed rotated point coordinates on the plane.
 * @throws std::invalid_argument If \f$ \|B - A\| < \epsilon \f$.
 * @throws PointNotOnThePlaneException If @p A or @p B is not on @p plane.
 * @ingroup Builders
 */
template <Real T, std::size_t N>
GeometryLib_API Vector<T, N> pointFromAngle(
    const Vector<T, N>& A,
    const Vector<T, N>& B,
    const Plane<T, N>& plane,
    T angle,
    bool inDegrees = false,
    T epsilon = T{1e-9}) {
    Vector<T, N> u1, u2;
    T r = detail::computeOrthonormalFrameND(A, B, plane, u1, u2, epsilon);
    T rad = inDegrees ? (angle * static_cast<T>(M_PI / 180.0)) : angle;
    return A + u1 * (r * std::cos(rad)) + u2 * (r * std::sin(rad));
}
```

---

## 3. Phase 2: Dynamic Reactive Class `DPointFromAngle<T, N>`

### Step 2.1 — Create Header File
**File:** `include/GeometryLib/dynamic/DPointFromAngle.hpp` *(new file)*

```mermaid
classDiagram
    class DynamicObj {
        <<abstract>>
        +bool exists_
        +void update()*
        +bool exists() const
        +void notifyChanged()
        +static nullValidate(DynamicObj*) DynamicObj*
    }
    class Point~T, N~ {
        +setPosition(Vector)
        +update()
    }
    class DPointFromAngle~T, N~ {
        -Point~T,N~* _A
        -Point~T,N~* _B
        -DPlaneObj~T,N~* _plane
        -const T* _rawAngle
        -DNumber~T~* _dynAngle
        -bool _inDegrees
        -T _epsilon
        +update()
        +setInDegrees(bool)
        +isInDegrees() const
    }
    DynamicObj <|-- Point
    Point <|-- DPointFromAngle
```

### Step 2.2 — Constructor Implementations
1. **2D Constructors ($N = 2$):**
   - Accept `Point<T, 2>* A`, `Point<T, 2>* B`, `const T* angle` or `DNumber<T>* angle`.
   - Null-validate via `DynamicObj::nullValidate()`.
   - Register dependencies with `DependencyGraph::instance().addDependency()`.
   - Call `update()`.

2. **$N$-D Constructors ($N \ge 2$):**
   - Accept `Point<T, N>* A`, `Point<T, N>* B`, `DPlaneObj<T, N>* plane`, `const T* angle` or `DNumber<T>* angle`.
   - Null-validate dependencies.
   - Register `_A`, `_B`, `_plane`, and `_dynAngle` (if applicable) with `DependencyGraph`.
   - Call `update()`.

### Step 2.3 — `update()` Implementation (5-Lines Rule)
```cpp
void update() override {
    if (!dependenciesExist()) { this->exists_ = false; return; }
    if (!validateGeometry())   { this->exists_ = false; return; }
    computePoint();
    this->exists_ = true;
}
```

#### Private Sub-methods:
- `bool dependenciesExist() const`: Checks `_A->exists() && _B->exists()`. If `_plane` is set, checks `_plane->exists()`. If `_dynAngle` is set, checks `_dynAngle->exists()`.
- `bool validateGeometry() const`: Checks `(*_B - *_A).square() >= _epsilon * _epsilon`. If `_plane != nullptr`, also checks `_plane->isInside(*_A, _epsilon) && _plane->isInside(*_B, _epsilon)`.
- `void computePoint()`: Retrieves current angle value, calls `pointFromAngle(*_A, *_B, ...)` (using 2D or $N$-D overload), and copies result into `*this`.

---

## 4. Phase 3: Comprehensive Unit Tests

### Step 3.1 — Static Builder Tests
**File:** `tests/builders/PointFromAngleTests.cpp` *(new file)*

| Test Name | Conditions / Inputs | Verification |
|---|---|---|
| `ZeroAngle2D` | $A=(0,0), B=(3,0), \alpha=0$ | Result == $(3, 0)$ |
| `RightAngle2D_Rad` | $A=(0,0), B=(2,0), \alpha=\pi/2$ | Result == $(0, 2)$ |
| `RightAngle2D_Deg` | $A=(0,0), B=(2,0), \alpha=90^\circ, \text{inDegrees}=\text{true}$ | Result == $(0, 2)$ |
| `StraightAngle2D` | $A=(1,1), B=(4,1), \alpha=\pi$ | Result == $(-2, 1)$ |
| `ReflexAngle2D` | $A=(0,0), B=(5,0), \alpha=3\pi/2$ | Result == $(0, -5)$ |
| `FullRotation2D` | $A=(2,3), B=(5,7), \alpha=2\pi$ | Result == $B$ |
| `NegativeAngle2D` | $A=(0,0), B=(2,0), \alpha=-\pi/2$ | Result == $(0, -2)$ |
| `AcuteAngle45_Deg` | $A=(0,0), B=(2,0), \alpha=45^\circ$ | Result == $(\sqrt{2}, \sqrt{2})$ |
| `AcuteAngle60_Deg` | $A=(0,0), B=(2,0), \alpha=60^\circ$ | Result == $(1, \sqrt{3})$ |
| `DistanceInvariance` | Random points $A, B$, angles $\alpha \in [-10, 10]$ | $\|P - A\|_2 == \|B - A\|_2$ within $10^{-9}$ |
| `CoincidentPointsThrow` | $A=(3,4), B=(3,4)$ | Throws `std::invalid_argument` |
| `3D_XYPlane` | $A=(1,1,0), B=(4,1,0)$, XY plane, $\alpha=90^\circ$ | Result == $(1, 4, 0)$ |
| `3D_XZPlane` | $A=(0,0,0), B=(0,0,3)$, XZ plane, $\alpha=90^\circ$ | Validated planar orthogonal rotation |
| `3D_TiltedPlane` | Tilted 3D plane with normal $(1, 1, 1)$, $\alpha \in \{0, \pi/2, \pi\}$ | Coplanarity, orthogonality, and norm preservation |
| `3D_ShearedBasis` | Plane with non-orthogonal basis $\mathbf{e}_1=(1,0,0), \mathbf{e}_2=(1,1,0)$ | Gram-Schmidt handles non-orthogonal input properly |
| `4D_Plane` | $N = 4$, 2D plane embedded in 4D space | Rotation and norm preservation in $\mathbb{R}^4$ |
| `OffPlanePointsThrow` | Point $A$ or $B$ not lying on plane | Throws `PointNotOnThePlaneException` |

---

### Step 3.2 — Dynamic Reactive Tests
**File:** `tests/dynamic/DPointFromAngleTests.cpp` *(new file)*

| Test Name | Conditions / Action | Verification |
|---|---|---|
| `InitialEvaluation2D` | Construct `DPointFromAngle` with 2D points and angle | `exists() == true`, coordinates match static calculation |
| `UpdateOnPivotMove` | Move center point $A$ via `setPosition()` | Point translates accordingly, radius preserved |
| `UpdateOnReferenceMove` | Move reference point $B$ via `setPosition()` | New radius and rotated position calculated |
| `UpdateOnAngleChange` | Modify dynamic angle via `DNumber` / scalar | Point rotates to new position |
| `DegenerateCollapse` | Move $B$ onto $A$ ($B = A$) | `exists()` becomes `false` |
| `DegenerateRecovery` | Move $B$ away from $A$ | `exists()` becomes `true` again |
| `ParentDisappearance` | Invalidate dependency (`A.setExists(false)`) | `exists()` becomes `false` |
| `NullPointerThrow` | Pass `nullptr` to constructor | Throws `std::invalid_argument` |
| `3D_PlanarMove` | Move $A$ off the supporting dynamic plane | `exists()` becomes `false` |

---

## 5. Phase 4: CMake Integration & Build Verification

### Step 4.1 — Register Test Sources in `CMakeLists.txt`
Add test executables:
```cmake
add_executable(PointFromAngleTests tests/builders/PointFromAngleTests.cpp)
target_link_libraries(PointFromAngleTests PRIVATE GeometryLib GTest::gtest_main)
add_test(NAME PointFromAngleTests COMMAND PointFromAngleTests)

add_executable(DPointFromAngleTests tests/dynamic/DPointFromAngleTests.cpp)
target_link_libraries(DPointFromAngleTests PRIVATE GeometryLib GTest::gtest_main)
add_test(NAME DPointFromAngleTests COMMAND DPointFromAngleTests)
```

### Step 4.2 — Build & Test Commands
```bash
cmake -B build -S .
cmake --build build -j
ctest --test-dir build --output-on-failure -R "(PointFromAngle|DPointFromAngle)"
```

---

## 6. Implementation Checklist & Milestones

- [x] **Milestone 1:** Implement helper functions in `include/GeometryLib/builders/Point.hpp` (`detail::computeOrthonormalFrame2D`, `detail::computePlaneBasisOrthonormal`, `detail::computeOrthonormalFrameND`).
- [x] **Milestone 2:** Implement static public overloads of `pointFromAngle()` (2D and $N$-D with Plane) with comprehensive Doxygen comments.
- [x] **Milestone 3:** Create `include/GeometryLib/dynamic/DPointFromAngle.hpp` with full reactive DAG integration, 5-line decomposed methods, and Doxygen.
- [x] **Milestone 4:** Implement `tests/builders/PointFromAngleTests.cpp` covering 2D, 3D, 4D, degrees/radians, and exceptions.
- [x] **Milestone 5:** Implement `tests/dynamic/DPointFromAngleTests.cpp` covering reactive updates, degeneracy collapse/recovery, and DAG lifecycle.
- [x] **Milestone 6:** Update `CMakeLists.txt`, compile clean with no warnings, and verify 100% test pass rate.
