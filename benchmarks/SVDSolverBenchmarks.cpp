/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <benchmark/benchmark.h>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <GeometryLib/builders/Random.hpp>
#include <Eigen/Dense>
#include <random>

using namespace GeometryLib;
using namespace GeometryLib::solvers;

// --- Solve Benchmarks ---

template <std::size_t Rows, std::size_t Cols>
static void BM_GeometryLib_SVDSolve(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto A = randomMatrix<double, Rows, Cols>(dist, engine);
    Vector<double, Rows> b;
    for (std::size_t i = 0; i < Rows; ++i) b[i] = dist(engine);

    for (auto _ : state) {
        auto x = SVDSolver<double, Rows, Cols>::solve(A, b);
        benchmark::DoNotOptimize(x);
    }
}

template <std::size_t Rows, std::size_t Cols>
static void BM_Eigen_SVDSolve(benchmark::State& state) {
    Eigen::Matrix<double, Rows, Cols> A;
    A.setRandom();
    Eigen::Vector<double, Rows> b;
    b.setRandom();

    for (auto _ : state) {
        Eigen::JacobiSVD<Eigen::Matrix<double, Rows, Cols>> svd(A, Eigen::ComputeFullU | Eigen::ComputeFullV);
        auto x = svd.solve(b);
        benchmark::DoNotOptimize(x);
    }
}

// --- Space Solver Benchmarks ---

template <std::size_t Rows, std::size_t Cols>
static void BM_GeometryLib_ColumnSpace(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto A = randomMatrix<double, Rows, Cols>(dist, engine);

    for (auto _ : state) {
        auto basis = SVDSolver<double, Rows, Cols>::orthoNormalColumnSpaceMatrix(A);
        benchmark::DoNotOptimize(basis);
    }
}

template <std::size_t Rows, std::size_t Cols>
static void BM_Eigen_ColumnSpace(benchmark::State& state) {
    Eigen::Matrix<double, Rows, Cols> A;
    A.setRandom();

    for (auto _ : state) {
        Eigen::JacobiSVD<Eigen::Matrix<double, Rows, Cols>> svd(A, Eigen::ComputeFullU);
        auto U = svd.matrixU();
        auto rank = svd.rank();
        auto basis = U.leftCols(rank);
        benchmark::DoNotOptimize(basis);
    }
}

template <std::size_t Rows, std::size_t Cols>
static void BM_GeometryLib_RowSpace(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto A = randomMatrix<double, Rows, Cols>(dist, engine);

    for (auto _ : state) {
        auto basis = SVDSolver<double, Rows, Cols>::orthoNormalRowSpaceMatrix(A);
        benchmark::DoNotOptimize(basis);
    }
}

template <std::size_t Rows, std::size_t Cols>
static void BM_Eigen_RowSpace(benchmark::State& state) {
    Eigen::Matrix<double, Rows, Cols> A;
    A.setRandom();

    for (auto _ : state) {
        Eigen::JacobiSVD<Eigen::Matrix<double, Rows, Cols>> svd(A, Eigen::ComputeFullV);
        auto V = svd.matrixV();
        auto rank = svd.rank();
        auto basis = V.leftCols(rank);
        benchmark::DoNotOptimize(basis);
    }
}

// Registering benchmarks
#define REGISTER_BENCHMARKS(R, C) \
    BENCHMARK_TEMPLATE(BM_GeometryLib_SVDSolve, R, C); \
    BENCHMARK_TEMPLATE(BM_Eigen_SVDSolve, R, C); \
    BENCHMARK_TEMPLATE(BM_GeometryLib_ColumnSpace, R, C); \
    BENCHMARK_TEMPLATE(BM_Eigen_ColumnSpace, R, C); \
    BENCHMARK_TEMPLATE(BM_GeometryLib_RowSpace, R, C); \
    BENCHMARK_TEMPLATE(BM_Eigen_RowSpace, R, C);

REGISTER_BENCHMARKS(4, 4)
REGISTER_BENCHMARKS(10, 10)
REGISTER_BENCHMARKS(20, 20)
REGISTER_BENCHMARKS(20, 10)
REGISTER_BENCHMARKS(10, 20)

BENCHMARK_MAIN();
