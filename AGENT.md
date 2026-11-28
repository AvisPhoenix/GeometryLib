# GeometryLib Project Guidelines

This project is a high-performance C++ Geometry Library designed for multi-dimensional geometric calculations. All contributions must adhere to the following core principles.

## Core Principles

### 1. High Performance Focus
- Optimize for speed and memory efficiency.
- Use efficient linear algebra solvers (e.g., SVD).
- Prefer compile-time optimizations (templates) where appropriate.
- Minimize heap allocations in performance-critical paths.

### 2. SOLID Principles
- **S**ingle Responsibility: Each class/function should have one job.
- **O**pen/Closed: Design for extension, not modification.
- **L**iskov Substitution: Subtypes must be substitutable for their base types.
- **I**nterface Segregation: Prefer specific interfaces over general ones.
- **D**ependency Inversion: Depend on abstractions, not concretions.

### 3. Clean Code
- Use descriptive and consistent naming conventions.
- Keep functions small and focused.
- Favor readability over cleverness (unless performance warrants a trade-off).
- Maintain rigorous unit test coverage.

### 4. The 5-Lines Principle
- Aim to keep function bodies to roughly **5 lines of code**.
- If a function grows larger, refactor by extracting logical steps into private helper methods.
- This ensures high readability and simplifies unit testing.

## Project Structure and Tools

- **Language**: C++ (Standard 20).
- **Subdirectories**:
  - `1-M/`: Linear objects (Lines, Rays, Segments).
  - `2-M/`: Circular objects (Circles, Arcs) and Planes.
  - `dynamic/`: Objects that can be updated based on other dynamic objects changes.
- **Building and Compiling**:
  - Use `compile.sh` (Unix) or `compile.ps1` (Windows) for a full rebuild (cleans the `build` directory and runs CMake).
  - Use `compile --update` (or `./compile.sh --update`) to quickly update changes without cleaning the build directory.
  - Add `D` (e.g., `./compile.sh D`) to build in **Debug** mode (defaults to Release).
  - Add `B` or `--bench` (e.g., `./compile.sh B` or `./compile.sh --update B`) to build benchmarks (disabled by default).
- **Unit Testing**: Tests are written in C++ using GoogleTest.
- **Helpers**:
  - `tools/testGenerator.py`: A Python helper script used to generate geometric examples and verify expected results during the creation of unit tests. It is *not* part of the library itself but a developer tool.

## Instructions for Agents
When working on this codebase:
1. Always run existing tests to ensure no regressions.
2. Follow the 5-lines rule strictly during refactors.
3. Ensure new geometric objects support the `DynamicObj` interface if they need to react to other dynamic objects changes.
