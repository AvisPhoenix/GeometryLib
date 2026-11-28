# Requirement 8: Angle Between Three Points

This document details the requirements and implementation details for calculating the angle between three points, both as a static computation (returning a scalar) and as a dynamic object that updates automatically when its dependency points change.

---

## 1. Mathematical Background

Given three points $A$, $B$, $C \in \mathbb{R}^N$, the **angle at $B$** (the vertex) is the angle $\angle ABC$ formed by the segments $\over{BA}$ and $\over{BC}$.

### Formula
The formula to calculate this depend if we have or not information about the  orientation of the plane where lives both segments $\over{BA}$ and $\over{BC}$. These formulas are calculated in radians, after this should be turn into grad in case we need it.

#### Without orientation ($N > 2$)
$$\text{dot} = (A - B) \cdot (C - B) $$ 
$$\text{cross\_mag} = \sqrt{\left((A - B) \cdot (A - B) \right)\left((C - B) \cdot (C - B) \right) - (\text{dot})^2}$$ 
$$\theta = \text{atan2}(\text{cross\_mag}, \text{dot})$$ 

#### 2D Space ($N = 2$, Implicitly Oriented)
When $N = 2$, the orientation is inherently defined by the standard 2D Cartesian coordinate system (counter-clockwise orientation, equivalent to an implicit normal vector $\hat{k} = (0, 0, 1)$). Therefore, no extra normal/orientation vector is required.

Given $V_1 = A - B = (A_x - B_x, A_y - B_y)$ and $V_2 = C - B = (C_x - B_x, C_y - B_y)$:
$$\text{dot} = V_1 \cdot V_2 = (A_x - B_x)(C_x - B_x) + (A_y - B_y)(C_y - B_y)$$
$$\text{cross\_2d} = V_1 \times V_2 = (A_x - B_x)(C_y - B_y) - (A_y - B_y)(C_x - B_x)$$
$$\theta = \text{atan2}(\text{cross\_2d}, \text{dot})$$
$$\theta = \text{mod}(\theta + 2\pi, 2\pi)$$

#### With orientation (General $N \ge 3$)
Given an orientation vector $N \in \mathbb{R}^{N}$:

First calculate the usual value:
$$\text{dot} = (A - B) \cdot (C - B) $$ 
$$\text{cross\_mag} = \sqrt{\left((A - B) \cdot (A - B) \right)\left((C - B) \cdot (C - B) \right) - (\text{dot})^2}$$ 
$$\theta_{abs} = \text{atan2}(\text{cross\_mag}, \text{dot})$$

Compute orthonormal base with Gram-Schmidt:
$$ U_{1} = \frac{A - B}{\|A - B\|} $$
$$ proy_{2} = (C - B) \cdot U_{1} $$
$$ V_{2} = (C - B) - (proy_{2} * U_{1}) $$

Compute orientation:
$$ orientation = N \cdot V_{2} $$

If orientation is negative:
  $$ \theta = 2*\pi - \theta_{abs}$$
else:
  $$ \theta = \theta_{abs} $$

Be sure we are in the range:
  $$\theta = \text{mod}(\theta + 2*\pi, 2*\pi)$$

Where:
- $V_1 \cdot V_2$ is the dot product of vectors $\overrightarrow{V_{1}}$ and $\overrightarrow{V_{2}}$.
- $\| V \|$ is the Euclidean norm.
- The result:
  - When $N = 2$ or with orientation info: the result $\theta \in [0, 2*\pi)$ is in **radians**. If the property **grad** / **inGrad** is true, the value should be converted into degrees $[0, 360)$ at the end.
  - When $N > 2$ without orientation info: The result $\theta \in [0, \pi]$ is in **radians**. If the property **grad** / **inGrad** is true, the value should be converted into degrees $[0, 180]$ at the end.

### Special Cases
- If $A = B$ or $C = B$, the angle is **undefined** (zero-length vector).
- If $A = C$ (and $A \neq B$), the angle is $0$.
- If $A$, $B$, $C$ are collinear with $B$ between $A$ and $C$, the angle is $\pi$.

---

## 2. API Design

### 2.1 Static Version

A free function (or set of overloads) that takes three `Vector<T, N>` points and returns the angle as a scalar `T`.

#### Target Location
- `include/GeometryLib/builders/Point.hpp` (add to existing builder functions)

#### Signature

```cpp
namespace GeometryLib {

/**
 * @brief Calculates the angle at vertex B formed by points A, B, C.
 * 
 * For N = 2, the oriented angle is calculated in [0, 2π) using the 2D coordinate system orientation.
 * For N > 2, the unoriented angle in [0, π] is returned.
 * 
 * @tparam T The scalar type (e.g., double, float).
 * @tparam N The dimension.
 * @param A First point.
 * @param B Vertex point (the angle is measured here).
 * @param C Third point.
 * @param grad If true, returns the angle in degrees ([0, 360) for N=2, [0, 180] for N>2).
 * @param epsilon Tolerance for degenerate checks.
 * @return T The angle in radians or degrees.
 * @throws std::invalid_argument if A == B or C == B (within epsilon).
 */
template <typename T, std::size_t N>
T angle(const Vector<T, N>& A, const Vector<T, N>& B, const Vector<T, N>& C, bool grad = false, T epsilon = T{1e-9});

/**
 * @brief Calculates the oriented angle at vertex B formed by points A, B, C given normal vector N (N >= 3).
 * 
 * @tparam T The scalar type.
 * @tparam N The dimension.
 * @param A First point.
 * @param B Vertex point.
 * @param C Third point.
 * @param N Orientation/normal vector.
 * @param grad If true, returns the angle in degrees ([0, 360)).
 * @param epsilon Tolerance for degenerate checks.
 * @return T The oriented angle in [0, 2π) (or [0, 360) degrees).
 * @throws std::invalid_argument if A == B or C == B (within epsilon).
 */
template <typename T, std::size_t N>
T angle(const Vector<T, N>& A, const Vector<T, N>& B, const Vector<T, N>& C, const Vector<T, N>& N, bool grad = false, T epsilon = T{1e-9});

} // namespace GeometryLib
```

### 2.2 Dynamic Version

A new class `DAngle<T, N>` class that inherits from `DNumber<T>` and stores the computed angle. When any of the three dependency points change, the angle is recomputed via `update()`.

#### Target Location
- `include/GeometryLib/dynamic/DAngle.hpp` (new file)

#### Signature

```cpp
namespace GeometryLib {

/**
 * @brief A dynamic angle object that monitors three dynamic points and 
 *        recomputes the angle at the vertex whenever dependencies change.
 * 
 * Inherits from DynamicObj. The angle value is stored and accessible via getValue().
 * For N = 2, oriented angle is automatically computed without requiring a normal vector.
 * 
 * @tparam T The scalar type.
 * @tparam N The dimension.
 */
template <typename T, std::size_t N>
class DAngle : public DNumber<T> {
public:
    /**
     * @brief Constructs a dynamic angle from three points.
     * @param A First point.
     * @param B Vertex point (angle measured here).
     * @param C Third point.
     * @throws std::invalid_argument if any pointer is nullptr.
     */
    DAngle(Point<T, N>* A, Point<T, N>* B, Point<T, N>* C);

    /**
     * @brief Updates the angle value based on current positions of A, B, C.
     * Sets exists_ = false if any dependency does not exist or if
     * A == B or C == B (degenerate case).
     */
    void update() override;

    /**
     * @brief Gets the current angle value in radians or degrees.
     * @return T The angle.
     */
    const T& getValue() const override;

    /**
     * @brief Set the orientation vector (Optional, for N >= 3).
     */
    void setNormalVector(Point<T, N>* N);

    /**
     * @brief Define if the result is in degrees or radians (Default false = radians).
     */
    bool grad = false;

    virtual ~DAngle() = default;

private:
    Point<T, N>* _A;
    Point<T, N>* _B;
    Point<T, N>* _C;
    Point<T, N>* _N = nullptr;
    T _value;
};

} // namespace GeometryLib
```

### 2.3 Implementation Notes

The `DAngle` class follows the same pattern as existing dynamic objects (`DDistancePoint`, `DReflectionPoint`, etc.):

1. **Constructor:** Validate non-null pointers using `DynamicObj::nullValidate()`. Store pointers and call `update()`.
2. **`update()` method:**
   - Check `_A->exists() && _B->exists() && _C->exists()`.
   - If any does not exist, set `exists_ = false` and return.
   - Compute vectors `BA = *_A - *_B` and `BC = *_C - *_B`.
   - Check for zero-length vectors (`BA.square() < epsilon` or `BC.square() < epsilon`). If degenerate, set `exists_ = false`.
   - If $N == 2$: compute the 2D oriented angle using $\text{atan2}(BA \times BC, BA \cdot BC)$ directly.
   - If $N > 2$: check if `_N != nullptr && _N->exists()`. If true, compute the oriented angle using Gram-Schmidt base and `_N`. Otherwise, calculate the unoriented angle.
   - If `grad` is true, convert the result from radians to degrees at the end.
   - Set `exists_ = true` and store the value.
3. **`getValue()`:** Return `_value`.

---

## 3. Corner Cases & Validations

1. **Coincident vertex:** If $A = B$ or $C = B$ (within epsilon):
   - *Static:* Throw `std::invalid_argument("Cannot compute angle: vertex coincides with another point.")`.
   - *Dynamic:* Set `exists_ = false`.

2. **All three coincident:** If $A = B = C$:
   - Same as above — caught by vertex coincidence check.

3. **Collinear points:**
   - If $B$ is between $A$ and $C$: angle is $\pi$. 
   - If $B$ is not between $A$ and $C$: angle is $0$.
   On both case we could have Floating-Point Underflow (The Negative Discriminant Case), When Three points are perfectly collinear (parallel or anti-parallel), the subtraction can yield a tiny negative number (e.g., -1e-16) instead of exactly 0.
   Avoid with:
   ```cpp
      // Fix 1: Guard against Zero Vectors
       // The angle with a zero vector is mathematically undefined.
       if (mag1_sq == 0.0 || mag2_sq == 0.0) {
           return 0.0; // Alternative: return std::numeric_limits<double>::quiet_NaN();
       }
   
       // Fix 2: Clamp precision errors to prevent sqrt(negative) -> NaN
       double cross_mag_sq = (mag1_sq * mag2_sq) - (dot * dot);
       double cross_mag = std::sqrt(std::max(0.0, cross_mag_sq));
  ```

5. **Dependency existence (dynamic):** In `update()`, check if all dependency pointers' `exists()` returns true. If any returns false, set `exists_ = false`.

---

## 4. Testing Plan

Add test cases in `tests/builders/AngleTests.cpp`:

### Static Tests
- **Right angle:** Points forming a 90° angle → verify result ≈ π/2.
- **2D Oriented Angle ($N=2$):** Test counter-clockwise angle ($> \pi$, e.g. 270° / $3\pi/2$) to verify oriented $[0, 2\pi)$ range without normal vector.
- **Zero angle:** $A = C$ (and $A \neq B$) → verify result ≈ 0.
- **Straight angle:** $A$, $B$, $C$ collinear with $B$ in the middle → verify result ≈ π.
- **Acute angle:** Known triangle with expected angle → verify within tolerance.
- **Obtuse angle:** Known triangle with expected angle → verify within tolerance.
- **Higher dimensions with normal:** Test with $N=3, 4$ and orientation vector to verify $[0, 2\pi)$ oriented calculation.
- **Higher dimensions without normal:** Test with $N=3, 4$ to verify $[0, \pi]$ unoriented calculation.
- **Degree conversion (`grad = true`):** Verify outputs are in $[0, 360)$ / $[0, 180]$.
- **Exception: A == B:** Verify `std::invalid_argument` is thrown.
- **Exception: C == B:** Verify `std::invalid_argument` is thrown.

### Dynamic Tests
- **Basic update (2D):** Create three `Point<T, 2>` objects, construct `DAngle`, verify oriented angle computation.
- **Movement:** Move one point, call `update()`, verify the angle changes correctly.
- **Degenerate after move:** Move $A$ to coincide with $B$, verify `exists()` returns false.
- **Recovery:** Move $A$ away from $B$, call `update()`, verify `exists()` returns true again.
- **Dependency non-existence:** Set a dependency point's `exists_` to false, verify `DAngle::exists()` returns false after `update()`.

Use `tools/testGenerator.py` to generate reference values for non-trivial angles.

---

## 5. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add a static angle calculation function and a dynamic angle object to the library.

Instructions:
1. Locate `include/GeometryLib/builders/Point.hpp` and review existing builder functions.
2. Implement a static `angle(A, B, C)` function that computes the angle at vertex B in radians using the dot product formula, with proper clamping and degenerate case validation (throw `std::invalid_argument` when vertex coincides with another point).
3. Create a new dynamic class `DAngle<T, N>` in `include/GeometryLib/dynamic/DAngle.hpp` that inherits from `DynamicObj`, holds three `Point<T, N>*` dependencies, stores the angle value, and overrides `update()` to validate dependency existence and geometric constraints, setting `exists_ = false` on failure.
4. Follow the existing `DynamicObj` pattern: use `nullValidate()` in the constructor, check `exists()` on all dependencies in `update()`, and clamp `std::acos` input to `[-1, 1]`.
5. Plan comprehensive unit tests in `tests/builders/AngleTests.cpp` covering right angles, zero angles, straight angles, acute/obtuse angles, higher dimensions, exceptions for degenerate cases, and dynamic update/dependency propagation scenarios.
6. Adhere to the 5-lines principle by extracting helper methods for degenerate checks and angle computation.
```
