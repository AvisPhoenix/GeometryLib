![GeometryLib Logo](/assets/Icon.png "GeometryLib")
# GeometryLib

A high-performance, template-based C++ dynamic library for efficient geometric operations, vector, and matrix algebra. Built with SOLID principles and optimized for multi-platform usage. This library used AI guided generation content with AntiGravity, but not all the code was IA generated.

## Features

- **Dynamic Library**: Support for SHARED library builds with visibility macros for Windows (DLL) and Linux/macOS.
- **Templated Dimensions**: Fix matrix and vector sizes at compile-time using `std::array` for maximum performance.
- **Comprehensive Geometry**:
    - **1-Manifold**: Circle, Arc, Line, Ray, Segment.
    - **2-Manifold**: Plane, Plane3D (specialized for 3D space).
- **Core Operations**:
    - Vector: Addition, subtraction, dot product, scalar product, norms ($L_1, L_2, (L_{2})^2$), and projection.
    - Matrix: Addition, subtraction, matrix multiplication, scalar product, determinant (Laplace expansion for $N \le 4$, $O(N^3)$ LU decomposition with partial pivoting for $N \ge 5$), transpose, and row/column accessors.
    - Triangle: Fast surface area evaluation via Gram determinant (requiring only a single square root).
- **Advanced Solvers**:
    - **SVDSolver**: Jacobi-based Singular Value Decomposition for solving linear systems ($Ax = b$), finding matrix rank, and calculating orthonormal bases for column/row spaces. Accelerated for underdetermined matrices ($Rows < Cols$) via compile-time SVD transpose decomposition ($A = V_t \Sigma_t^T U_t^T$).
- **Optimized Geometric Tests**:
    - Avoids square roots in distance and perimeter queries (`Circle`, `Arc`, `FreePolygon`) using squared Euclidean thresholds.
    - Zero-overhead coplanarity testing (`areOnSamePlane`) using a 3x3 Gram determinant without exception unwinding.
- **Dynamic & Reactive Geometry**:
    - **Dynamic Objects**: Base class for objects that update reactively.
    - specialized points: `DIntersectPoint` (intersection of dynamic objects), `DReflectionPoint` (reflection across linear objects), `DDistancePoint` (point at specific distance).
- **Unified Intersection Logic**: Clean, modular intersection builders for mixing various geometric types.
- **Performance Optimized**: Competitive benchmarks against Eigen 3.
- **Clean Code**: Adheres to the 5-line function principle and SOLID design.

## Project Structure

- `include/GeometryLib/`:
    - `1-M/`: 1-Manifold objects (Line, Ray, Segment, etc.)
    - `2-M/`: 2-Manifold objects (Plane, Plane3D, Circle, Arc, etc.)
    - `builders/`: Factories for creating geometric objects and calculating intersections.
    - `dynamic/`: Reactive geometry system.
    - `solvers/`: Mathematical solvers (SVD, etc.).
    - `Vector.hpp`, `Matrix.hpp`: Core linear algebra.

## Prerequisites

- **CMake** (v3.14+)
- **C++17 Compiler** (GCC, Clang, or MSVC)
- **Git** (for fetching testing/benchmark dependencies)

## Compilation & Installation

### Local Build

To compile the library, tests, and benchmarks:

Manual compilation
```bash
mkdir build && cd build
# Build in Release mode for best performance
cmake -DCMAKE_BUILD_TYPE=Release ..
cmake --build . -j$(nproc)
```
#### Use Compile Script
Bash Command (linux / macos)
```bash
./compile.sh
```
Powershell (windows)
```powershell
compile.ps1
```
By default the command clear the build folder and create from zero all and use the Release version

##### Arguments
- `--update`: Do not remove the build folder only update the changes
- `D`: Build debug version
- `B` or `--bench`: Build the benchmarks (disable by default)

### Running Tests and Benchmarks

```bash
# Run unit tests
./build/GeometryLibTests

# Run performance benchmarks
./build/GeometryLibBenchmark
```

### Run Specific Test
```bash
./build/GeometryLibTests --gtest_filter=SegmentTest.ProjectionAndDistance
```

### Local Debug

To compile on debug mode the library, tests:

```bash
# Build in Release mode for best performance
cmake -DCMAKE_BUILD_TYPE=Debug -S . -B build
cmake --build build
gdb ./build/GeometryLibTests
break SegmentTests.cpp:44
run --gtest_filter=SegmentTest.ProjectionAndDistance
```
## Adding GeometryLib to Your Project

### Using CMake `FetchContent` (Recommended)

Add the following to your `CMakeLists.txt`:

```cmake
include(FetchContent)

FetchContent_Declare(
  GeometryLib
  GIT_REPOSITORY https://github.com/AvisPhoenix/GeometryLib.git
  GIT_TAG v1.0.0
)
FetchContent_MakeAvailable(GeometryLib)

# Link to your executable
target_link_libraries(your_app PRIVATE GeometryLib)
```

### Manual Integration

1. Copy the `include/GeometryLib` directory to your project's include path.
2. Link against the generated shared library (`libGeometryLib.so` or `GeometryLib.dll`).

## Usage Examples

### Vector & Matrix Algebra

```cpp
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Matrix.hpp>
#include <iostream>

using namespace GeometryLib;

// --- Vector Operations ---
// Initialize with initializer list
Vector<double, 3> v1({1.0, 2.0, 3.0});
Vector<double, 3> v2({4.0, 5.0, 6.0});

// Basic arithmetic
auto v3 = v1 + v2;
auto v4 = v1 * 2.0;

// Dot product
double dot = v1 * v2; 

// Norm and Normalization
double magnitude = v1.norm2();
v1.normalize();

// --- Matrix Operations ---
Matrix<double, 3, 3> A;
A(0,0) = 1.0; A(0,1) = 0.0; A(0,2) = 0.0;
A(1,0) = 0.0; A(1,1) = 2.0; A(1,2) = 0.0;
A(2,0) = 0.0; A(2,1) = 0.0; A(2,2) = 3.0;

// Matrix-Vector multiplication
Vector<double, 3> b = A * v2;

// Matrix-Matrix multiplication
Matrix<double, 3, 3> B = A * A;

// Transpose and Determinant
auto AT = A.transpose();
double determinant = A.det();
```

### Plane Operations

```cpp
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/Vector.hpp>

using namespace GeometryLib;

// Define a plane in 3D using origin and two basis vectors
Vector<double, 3> origin({0.0, 0.0, 0.0});
Vector<double, 3> e1({1.0, 0.0, 0.0});
Vector<double, 3> e2({0.0, 1.0, 0.0});
Plane<double, 3> p(origin, e1, e2);

// Project a point onto the plane
Vector<double, 3> point({1.0, 1.0, 5.0});
auto projected = p.getProjection(point); // Result: (1.0, 1.0, 0.0)
```

### SVD Solver

```cpp
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <GeometryLib/Matrix.hpp>

using namespace GeometryLib::solvers;

Matrix<double, 2, 2> A;
A(0,0) = 1; A(0,1) = 2;
A(1,0) = 3; A(1,1) = 4;
Vector<double, 2> b({5, 11});

// Solve Ax = b
auto x = SVDSolver<double, 2, 2>::solve(A, b);
```

### Dynamic Objects

```cpp
#include <GeometryLib/dynamic/DIntersectPoint.hpp>
#include <GeometryLib/builders/Linear.hpp>

// Dynamic intersection point that updates when input objects change
DIntersectPoint<double, 2> dip(&line1, &line2);
dip.update();
if (dip.exists()) {
    auto p = dip.getPoint();
}
```

## License

This project is licensed under the Mozilla Public License 2.0.
