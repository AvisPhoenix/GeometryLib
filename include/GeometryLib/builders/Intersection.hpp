/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Intersection.hpp
 * @brief Aggregate header including static intersection algorithms for geometric primitives.
 * @ingroup Builders
 * @details Concurrently includes specialized intersection solvers for:
 *          - Line-Line, Line-Ray, and Segment intersections via @ref GeometryLib::intersect "intersect".
 *          - Circle-Circle intersections via @ref GeometryLib::intersect "intersect".
 *          - Linear-Circle intersections via @ref GeometryLib::intersect "intersect".
 *          - Hyperplane-Line intersections via @ref GeometryLib::intersect "intersect".
 *          - Hyperplane-Plane intersections via @ref GeometryLib::intersect "intersect".
 *          - Conic section intersection routines (Linear-Conic, Conic-Conic, Circle-Conic).
 *          - Polygon and Triangle intersections (Linear-Polygon, Linear-Triangle, Polygon-Conic).
 */

#include "intersections/LinearLinear.hpp"
#include "intersections/CircleCircle.hpp"
#include "intersections/LinearCircle.hpp"
#include "intersections/PlaneLine.hpp"
#include "intersections/PlanePlane.hpp"
#include "intersections/ConicUtils.hpp"
#include "intersections/LinearConic.hpp"
#include "intersections/ConicConic.hpp"
#include "intersections/CircleConic.hpp"
#include "intersections/PolygonConic.hpp"
#include "intersections/LinearPolygon.hpp"
#include "intersections/LinearTriangle.hpp"
