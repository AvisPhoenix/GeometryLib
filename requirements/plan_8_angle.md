# Implementation Plan: Angle Between Three Points (Requirement 8)

> [!NOTE]
> This plan covers the full implementation of **static angle functions** and the **dynamic `DAngle<T, N>` class**, including 2D implicit coordinate orientation, following the project's existing patterns, SOLID principles, and the 5-lines rule.

---

## Overview

```mermaid
graph TD
    A["Static angle() functions<br/>(Point.hpp)"] --> H["detail:: helpers<br/>(validation + 2D/3D math)"]
    B["DAngle&lt;T, N&gt; class<br/>(DAngle.hpp)"] --> C["DNumber&lt;T&gt;"]
    B --> A
    C --> D["DynamicObj"]
    E["AngleTests.cpp<br/>(static tests)"] --> A
    F["DAngleTests.cpp<br/>(dynamic tests)"] --> B
    G["CMakeLists.txt"] --> E
    G --> F
```

### Files to Create / Modify

| Action | File | Purpose |
|--------|------|---------|
| **Modify** | [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp) | Add static `angle()` overloads + detail helpers (2D oriented, unoriented, and general oriented) |
| **Create** | `include/GeometryLib/dynamic/DAngle.hpp` | New `DAngle<T, N>` dynamic class |
| **Create** | `tests/builders/AngleTests.cpp` | Unit tests for static `angle()` |
| **Create** | `tests/dynamic/DAngleTests.cpp` | Unit tests for `DAngle<T, N>` |
| **Modify** | [CMakeLists.txt](file:///home/deck/Documents/dev/CPP/GeometryLib/CMakeLists.txt) | Register new test source files |

---

## Phase 1: Static Angle Functions

### Step 1.1 — Add `detail::` helper: degenerate validation

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

```cpp
template <typename T, std::size_t N>
void validateAnglePoints(const Vector<T, N>& A, const Vector<T, N>& B,
                         const Vector<T, N>& C, T epsilon) {
    Vector<T, N> BA = A - B;
    Vector<T, N> BC = C - B;
    if (BA.square() < epsilon) throw std::invalid_argument("Cannot compute angle: vertex coincides with point A.");
    if (BC.square() < epsilon) throw std::invalid_argument("Cannot compute angle: vertex coincides with point C.");
}
```

**Rationale:** Extracts the degenerate-case check into a reusable helper (5-lines principle).

---

### Step 1.2 — Add `detail::` helper: 2D oriented angle computation ($N = 2$)

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

```cpp
template <typename T>
T computeAngle2D(const Vector<T, 2>& BA, const Vector<T, 2>& BC) {
    T dot = BA[0] * BC[0] + BA[1] * BC[1];
    T cross_2d = BA[0] * BC[1] - BA[1] * BC[0];
    T theta = std::atan2(cross_2d, dot);
    return std::fmod(theta + T{2} * M_PI, T{2} * M_PI);
}
```

**Key detail:** In 2D ($\mathbb{R}^2$), orientation is inherently established by the coordinate system. Using the 2D cross product $V_1 \times V_2 = V_{1x} V_{2y} - V_{1y} V_{2x}$ directly yields the oriented angle in $[0, 2\pi)$ without needing any extra vector.

---

### Step 1.3 — Add `detail::` helper: unoriented angle computation ($N > 2$)

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

```cpp
template <typename T, std::size_t N>
T computeAngleUnoriented(const Vector<T, N>& BA, const Vector<T, N>& BC) {
    T dot = BA * BC;
    T cross_mag_sq = (BA.square() * BC.square()) - (dot * dot);
    T cross_mag = std::sqrt(std::max(T{0}, cross_mag_sq));
    return std::atan2(cross_mag, dot);
}
```

**Key detail:** `std::max(T{0}, cross_mag_sq)` guards against the floating-point negative discriminant issue on collinear points.

---

### Step 1.4 — Add `detail::` helper: orientation computation with normal vector (Gram-Schmidt)

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

```cpp
template <typename T, std::size_t N>
T computeOrientation(const Vector<T, N>& BA, const Vector<T, N>& BC,
                     const Vector<T, N>& normal) {
    Vector<T, N> U1 = BA / static_cast<T>(BA.norm2());
    T proj = BC * U1;
    Vector<T, N> V2 = BC - (U1 * proj);
    return normal * V2;
}

template <typename T, std::size_t N>
T computeAngleOriented(const Vector<T, N>& BA, const Vector<T, N>& BC,
                       const Vector<T, N>& normal) {
    T theta_abs = computeAngleUnoriented(BA, BC);
    T orientation = computeOrientation(BA, BC, normal);
    T theta = (orientation < T{0}) ? (T{2} * M_PI - theta_abs) : theta_abs;
    return std::fmod(theta + T{2} * M_PI, T{2} * M_PI);
}
```

---

### Step 1.5 — Add `detail::` helper: radians-to-degrees conversion

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib::detail`

```cpp
template <typename T>
T toGrad(T radians) {
    return radians * (T{180} / static_cast<T>(M_PI));
}
```

---

### Step 1.6 — Add public `angle()` free function (without normal vector)

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib`

```cpp
template <typename T, std::size_t N>
T angle(const Vector<T, N>& A, const Vector<T, N>& B,
        const Vector<T, N>& C, bool grad = false, T epsilon = T{1e-9}) {
    detail::validateAnglePoints(A, B, C, epsilon);
    T theta;
    if constexpr (N == 2) {
        theta = detail::computeAngle2D(A - B, C - B);
    } else {
        theta = detail::computeAngleUnoriented(A - B, C - B);
    }
    return grad ? detail::toGrad(theta) : theta;
}
```

> [!IMPORTANT]
> - For **$N = 2$**, returns the **oriented angle** in $[0, 2\pi)$ (or $[0, 360)$ degrees).
> - For **$N > 2$**, returns the **unoriented angle** in $[0, \pi]$ (or $[0, 180]$ degrees).
> - Throws `std::invalid_argument` on degenerate inputs ($A = B$ or $C = B$).

---

### Step 1.7 — Add public `angle()` free function with normal vector ($N \ge 3$)

**File:** [Point.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Point.hpp)  
**Location:** Inside `namespace GeometryLib`

```cpp
template <typename T, std::size_t N>
T angle(const Vector<T, N>& A, const Vector<T, N>& B,
        const Vector<T, N>& C, const Vector<T, N>& normal,
        bool grad = false, T epsilon = T{1e-9}) {
    detail::validateAnglePoints(A, B, C, epsilon);
    T theta = detail::computeAngleOriented(A - B, C - B, normal);
    return grad ? detail::toGrad(theta) : theta;
}
```

---

## Phase 2: Dynamic `DAngle<T, N>` Class

### Step 2.1 — Create header file

**File:** `include/GeometryLib/dynamic/DAngle.hpp` *(new file)*

#### Structure

```mermaid
classDiagram
    class DynamicObj {
        <<abstract>>
        +bool exists_
        +void update()*
        +bool exists() const
        +static nullValidate(DynamicObj*) DynamicObj*
    }
    class DNumber~T~ {
        <<abstract>>
        +const T& getValue() const*
    }
    class DAngle~T, N~ {
        -Point~T,N~* _A
        -Point~T,N~* _B
        -Point~T,N~* _C
        -Point~T,N~* _N
        -T _value
        +bool inGrad
        +DAngle(Point* A, Point* B, Point* C)
        +void update()
        +const T& getValue() const
        +void setNormalVector(Point~T,N~* N)
    }
    DynamicObj <|-- DNumber
    DNumber <|-- DAngle
```

---

### Step 2.2 — Constructor

```cpp
DAngle(Point<T, N>* A, Point<T, N>* B, Point<T, N>* C)
    : DNumber<T>(),
      _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
      _B(static_cast<Point<T, N>*>(DynamicObj::nullValidate(B))),
      _C(static_cast<Point<T, N>*>(DynamicObj::nullValidate(C))),
      _N(nullptr),
      inGrad(false),
      _value(T{})
{
    DAngle::update();
}
```

---

### Step 2.3 — `update()` method & helpers

```cpp
void update() override {
    if (!dependenciesExist()) { this->exists_ = false; return; }
    if (isDegenerate())       { this->exists_ = false; return; }
    _value = computeAngle();
    this->exists_ = true;
}
```

#### Private helpers:

| Helper | Responsibility |
|--------|---------------|
| `bool dependenciesExist()` | Returns `_A->exists() && _B->exists() && _C->exists()` (and `_N->exists()` if `_N != nullptr`) |
| `bool isDegenerate()` | Returns `true` if `BA.square() < epsilon` or `BC.square() < epsilon` |
| `T computeAngle()` | If `N == 2`: calls `detail::computeAngle2D`. Else if `_N != nullptr`: calls `detail::computeAngleOriented`. Else: calls `detail::computeAngleUnoriented`. Converts to degrees if `inGrad == true`. |

```cpp
T computeAngle() const {
    Vector<T, N> BA = *_A - *_B;
    Vector<T, N> BC = *_C - *_B;
    T theta;
    if constexpr (N == 2) {
        theta = detail::computeAngle2D(BA, BC);
    } else {
        if (_N != nullptr && _N->exists()) {
            theta = detail::computeAngleOriented(BA, BC, *_N);
        } else {
            theta = detail::computeAngleUnoriented(BA, BC);
        }
    }
    return inGrad ? detail::toGrad(theta) : theta;
}
```

---

### Step 2.4 — `getValue()` and `setNormalVector()`

```cpp
const T& getValue() const override { return _value; }

void setNormalVector(Point<T, N>* normalPoint) {
    _N = normalPoint;
    update();
}
```

---

## Phase 3: Unit Tests

### Step 3.1 — Static Angle Tests

**File:** `tests/builders/AngleTests.cpp` *(new file)*

| Test Case | Description | Expected |
|-----------|-------------|----------|
| `RightAngle2D` | Points forming 90° in 2D counter-clockwise | `≈ π/2` |
| `RightAngle2D_Grad` | Same, with `grad=true` | `≈ 90.0` |
| `ReflexAngle2D` | Points forming 270° in 2D counter-clockwise | `≈ 3π/2` (oriented in 2D) |
| `ReflexAngle2D_Grad` | Same, with `grad=true` | `≈ 270.0` |
| `ZeroAngle2D` | $A = C$ (and $A \neq B$) | `≈ 0` |
| `StraightAngle2D` | Collinear, $B$ in middle | `≈ π` |
| `AcuteAngle2D` | Known 60° triangle | `≈ π/3` |
| `ObtuseAngle2D` | Known 120° angle | `≈ 2π/3` |
| `RightAngle3D_Unoriented` | 90° in 3D without normal | `≈ π/2` in $[0, \pi]$ |
| `HigherDimension4D` | 90° in 4D | `≈ π/2` |
| `OrientedAngle3D_Positive` | 3D oriented angle with normal vector | expected oriented value in $[0, 2\pi)$ |
| `OrientedAngle3D_Negative` | 3D oriented angle with reversed normal | `≈ 2π - θ_abs` |
| `ThrowOnA_equals_B` | $A = B$ | `EXPECT_THROW(std::invalid_argument)` |
| `ThrowOnC_equals_B` | $C = B$ | `EXPECT_THROW(std::invalid_argument)` |
| `ThrowOnAllEqual` | $A = B = C$ | `EXPECT_THROW(std::invalid_argument)` |

---

### Step 3.2 — Dynamic Angle Tests

**File:** `tests/dynamic/DAngleTests.cpp` *(new file)*

| Test Case | Description | Expected |
|-----------|-------------|----------|
| `InitialValue2D` | Construct `DAngle` with 3 2D points | `exists() == true`, `getValue() ≈ expected` |
| `ReflexAngle2D` | 2D dynamic angle > 180° | `getValue() ≈ 3π/2` |
| `NullPointerThrows` | Pass `nullptr` as dependency | `EXPECT_THROW(std::invalid_argument)` |
| `UpdateAfterMove` | Move point A, call `update()` | Value updates correctly |
| `DegenerateAfterMove` | Move $A$ to coincide with $B$ | `exists() == false` |
| `RecoveryAfterMove` | Move $A$ away from $B$ again | `exists() == true`, correct value |
| `DependencyNonExistence` | Set dependency `exists_ = false` | `DAngle::exists() == false` |
| `DependencyRecovery` | Restore dependency existence | `DAngle::exists() == true` |
| `WithOrientation3D` | Set normal vector in 3D, verify oriented angle | Oriented value in $[0, 2\pi)$ |
| `GradMode` | Set `inGrad = true`, verify output | Value in degrees |
| `SetNormalVectorTriggersUpdate` | Call `setNormalVector()` | Value updates |

---

## Phase 4: Build Integration

### Step 4.1 — Update `CMakeLists.txt`

Add the two new test files to the `add_executable(GeometryLibTests ...)` source list:

```cmake
tests/builders/AngleTests.cpp
tests/dynamic/DAngleTests.cpp
```

---

## Phase 5: Verification

### Step 5.1 — Compile and Run Tests

```bash
./compile.sh          # Full rebuild
./build/GeometryLibTests --gtest_filter="*Angle*"
```

### Step 5.2 — Regression Check

```bash
./build/GeometryLibTests   # Run ALL tests to verify no regressions
```

---

## Execution Order Summary

```mermaid
gantt
    title Implementation Sequence
    dateFormat X
    axisFormat %s

    section Phase 1 - Static
    Step 1.1 Validation helper         :a1, 0, 1
    Step 1.2 2D oriented helper        :a2, 1, 2
    Step 1.3 Unoriented helper         :a3, 2, 3
    Step 1.4 General oriented helper   :a4, 2, 3
    Step 1.5 toGrad helper             :a5, 2, 3
    Step 1.6 Public angle() (2D/ND)    :a6, 3, 4
    Step 1.7 Public angle() w/ normal  :a7, 3, 4

    section Phase 2 - Dynamic
    Step 2.1 Create DAngle.hpp         :b1, 4, 5
    Step 2.2 Constructor               :b2, 5, 6
    Step 2.3 update() + 2D/3D compute  :b3, 6, 7
    Step 2.4 getValue/setNormal        :b4, 7, 8

    section Phase 3 - Tests
    Step 3.1 Static AngleTests.cpp     :c1, 8, 9
    Step 3.2 Dynamic DAngleTests.cpp   :c2, 9, 10

    section Phase 4 - Build
    Step 4.1 CMakeLists.txt            :d1, 10, 11

    section Phase 5 - Verify
    Step 5.1 Compile & run angle tests :e1, 11, 12
    Step 5.2 Full regression run       :e2, 12, 13
```

---

## Design Decisions & Notes

- **2D Implicit Orientation:** When $N = 2$, orientation is determined by the standard counter-clockwise Cartesian plane using the 2D cross product. No normal vector is required and results span $[0, 2\pi)$ (or $[0, 360)$).
- **$N > 2$ Unoriented vs Oriented:** For $N > 2$, calling `angle(A, B, C)` returns the unoriented angle in $[0, \pi]$ ($[0, 180]$ deg). Passing a normal vector `angle(A, B, C, normal)` computes the oriented angle in $[0, 2\pi)$ ($[0, 360)$ deg).
- **Compile-time dispatch:** `if constexpr (N == 2)` is used in `angle()` and `DAngle::computeAngle()` to ensure zero overhead and compile-time specialization for 2D vs N-D spaces.
- **5-lines principle:** All core routines are broken down into granular `detail::` helpers and class helper methods.
- **Robustness:** Handles zero vectors, collinear points without NaN/underflow (`std::max(T{0}, cross_mag_sq)`), and invalid pointers/dependencies gracefully.
