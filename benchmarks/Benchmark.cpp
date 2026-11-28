/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <benchmark/benchmark.h>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/builders/Random.hpp>
#include <Eigen/Dense>
#include <random>

using namespace GeometryLib;

static void BM_GeometryLib_Multiply_4(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto m1 = randomMatrix<double, 4, 4>(dist, engine);
    auto m2 = randomMatrix<double, 4, 4>(dist, engine);
    for (auto _ : state) {
        auto m3 = m1 * m2;
        benchmark::DoNotOptimize(m3);
    }
}
BENCHMARK(BM_GeometryLib_Multiply_4);

static void BM_Eigen_Multiply_4(benchmark::State& state) {
    Eigen::Matrix<double, 4, 4> m1, m2;
    m1.setRandom(); m2.setRandom();
    for (auto _ : state) {
        auto m3 = m1 * m2;
        benchmark::DoNotOptimize(m3);
    }
}
BENCHMARK(BM_Eigen_Multiply_4);

static void BM_GeometryLib_MultiplyT_100(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto m1 = randomMatrix<double, 100, 100>(dist, engine);
    auto m2 = randomMatrix<double, 100, 100>(dist, engine);
    for (auto _ : state) {
        auto m3 = m1.multiplyT(m2);
        benchmark::DoNotOptimize(m3);
    }
}
BENCHMARK(BM_GeometryLib_MultiplyT_100);

static void BM_Eigen_Multiply_100(benchmark::State& state) {
    Eigen::Matrix<double, 100, 100> m1, m2;
    m1.setRandom(); m2.setRandom();
    for (auto _ : state) {
        auto m3 = m1 * m2;
        benchmark::DoNotOptimize(m3);
    }
}
BENCHMARK(BM_Eigen_Multiply_100);

static void BM_GeometryLib_Det(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto m = randomMatrix<double, 4, 4>(dist, engine);
    
    for (auto _ : state) {
        double d = m.det();
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_GeometryLib_Det);

static void BM_Eigen_Det(benchmark::State& state) {
    Eigen::Matrix<double, 4, 4> m;
    m.setRandom();
    
    for (auto _ : state) {
        double d = m.determinant();
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_Eigen_Det);

// --- Geometry Geometry Benchmarks ---

#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <Eigen/Geometry>

static void BM_GeometryLib_Line_Distance(benchmark::State& state) {
    Vector<double, 3> start({0.0, 0.0, 0.0}), end({1.0, 1.0, 1.0});
    Line<double, 3> line(start, end);
    Vector<double, 3> p({2.0, 1.0, 0.0});
    for (auto _ : state) {
        double d = line.getDistance(p);
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_GeometryLib_Line_Distance);

static void BM_Eigen_Line_Distance(benchmark::State& state) {
    Eigen::Vector3d start(0.0, 0.0, 0.0), dir(1.0, 1.0, 1.0);
    dir.normalize();
    Eigen::ParametrizedLine<double, 3> line(start, dir);
    Eigen::Vector3d p(2.0, 1.0, 0.0);
    for (auto _ : state) {
        double d = line.distance(p);
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_Eigen_Line_Distance);

static void BM_GeometryLib_Segment_Distance(benchmark::State& state) {
    Vector<double, 3> start({0.0, 0.0, 0.0}), end({1.0, 1.0, 1.0});
    Segment<double, 3> seg(start, end);
    Vector<double, 3> p({2.0, 1.0, 0.0});
    for (auto _ : state) {
        double d = seg.getDistance(p);
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_GeometryLib_Segment_Distance);

static void BM_Eigen_Segment_Distance_Manual(benchmark::State& state) {
    Eigen::Vector3d start(0.0, 0.0, 0.0), end(1.0, 1.0, 1.0);
    Eigen::Vector3d dir = end - start;
    double sq_norm = dir.squaredNorm();
    Eigen::Vector3d p(2.0, 1.0, 0.0);
    for (auto _ : state) {
        double t = dir.dot(p - start) / sq_norm;
        Eigen::Vector3d closest;
        if (t < 0.0) closest = start;
        else if (t > 1.0) closest = end;
        else closest = start + dir * t;
        double d = (p - closest).norm();
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_Eigen_Segment_Distance_Manual);

static void BM_GeometryLib_Ray_Distance(benchmark::State& state) {
    Vector<double, 3> start({0.0, 0.0, 0.0}), end({1.0, 1.0, 1.0});
    Ray<double, 3> ray(start, end);
    Vector<double, 3> p({2.0, 1.0, 0.0});
    for (auto _ : state) {
        double d = ray.getDistance(p);
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_GeometryLib_Ray_Distance);

static void BM_Eigen_Ray_Distance_Manual(benchmark::State& state) {
    Eigen::Vector3d start(0.0, 0.0, 0.0), end(1.0, 1.0, 1.0);
    Eigen::Vector3d dir = end - start;
    double sq_norm = dir.squaredNorm();
    Eigen::Vector3d p(2.0, 1.0, 0.0);
    for (auto _ : state) {
        double t = dir.dot(p - start) / sq_norm;
        Eigen::Vector3d closest;
        if (t < 0.0) closest = start;
        else closest = start + dir * t;
        double d = (p - closest).norm();
        benchmark::DoNotOptimize(d);
    }
}
BENCHMARK(BM_Eigen_Ray_Distance_Manual);

static void BM_GeometryLib_Vector_isParallel(benchmark::State& state) {
    Vector<double, 3> v1({1.0, 1.0, 1.0}), v2({2.0, 2.0, 2.0});
    for (auto _ : state) {
        bool res = v1.isParallel(v2);
        benchmark::DoNotOptimize(res);
    }
}
BENCHMARK(BM_GeometryLib_Vector_isParallel);

static void BM_Eigen_Vector_isParallel_Manual(benchmark::State& state) {
    Eigen::Vector3d v1(1.0, 1.0, 1.0), v2(2.0, 2.0, 2.0);
    for (auto _ : state) {
        double n1 = v1.norm();
        double n2 = v2.norm();
        double dot = std::abs(v1.dot(v2));
        bool res = std::abs(dot - n1 * n2) < 1e-9;
        benchmark::DoNotOptimize(res);
    }
}
BENCHMARK(BM_Eigen_Vector_isParallel_Manual);

static void BM_GeometryLib_Vector_isSameDirection(benchmark::State& state) {
    Vector<double, 3> v1({1.0, 1.0, 1.0}), v2({2.0, 2.0, 2.0});
    for (auto _ : state) {
        bool res = v1.isSameDirection(v2);
        benchmark::DoNotOptimize(res);
    }
}
BENCHMARK(BM_GeometryLib_Vector_isSameDirection);

static void BM_Eigen_Vector_isSameDirection_Manual(benchmark::State& state) {
    Eigen::Vector3d v1(1.0, 1.0, 1.0), v2(2.0, 2.0, 2.0);
    for (auto _ : state) {
        double n1 = v1.norm();
        double n2 = v2.norm();
        double dot = v1.dot(v2);
        bool res = std::abs(dot - n1 * n2) < 1e-9;
        benchmark::DoNotOptimize(res);
    }
}
BENCHMARK(BM_Eigen_Vector_isSameDirection_Manual);

BENCHMARK_MAIN();

template <std::size_t Rows, std::size_t Cols>
static void BM_GeometryLib_Transpose(benchmark::State& state) {
    std::mt19937 engine(42);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    auto m = randomMatrix<double, Rows, Cols>(dist, engine);
    for (auto _ : state) {
        auto res = m.transpose();
        benchmark::DoNotOptimize(res);
    }
}

template <std::size_t Rows, std::size_t Cols>
static void BM_Eigen_Transpose(benchmark::State& state) {
    Eigen::Matrix<double, Rows, Cols> m;
    m.setRandom();
    for (auto _ : state) {
        auto res = m.transpose();
        benchmark::DoNotOptimize(res);
    }
}

#define REGISTER_TRANSPOSE_BENCHMARKS(N) \
    BENCHMARK_TEMPLATE(BM_GeometryLib_Transpose, N, N); \
    BENCHMARK_TEMPLATE(BM_Eigen_Transpose, N, N);

REGISTER_TRANSPOSE_BENCHMARKS(4)
REGISTER_TRANSPOSE_BENCHMARKS(20)
REGISTER_TRANSPOSE_BENCHMARKS(100)
