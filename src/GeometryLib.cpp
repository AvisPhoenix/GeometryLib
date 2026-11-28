/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Matrix.hpp>

namespace GeometryLib {

// Explicit instantiations for common types and dimensions
template class GeometryLib_API Vector<int, 2>;
template class GeometryLib_API Vector<int, 3>;
template class GeometryLib_API Vector<int, 4>;
template class GeometryLib_API Vector<float, 2>;
template class GeometryLib_API Vector<float, 3>;
template class GeometryLib_API Vector<float, 4>;
template class GeometryLib_API Vector<double, 2>;
template class GeometryLib_API Vector<double, 3>;
template class GeometryLib_API Vector<double, 4>;

template class GeometryLib_API Matrix<int, 2, 2>;
template class GeometryLib_API Matrix<int, 3, 3>;
template class GeometryLib_API Matrix<float, 2, 2>;
template class GeometryLib_API Matrix<float, 3, 3>;
template class GeometryLib_API Matrix<double, 2, 2>;
template class GeometryLib_API Matrix<double, 3, 3>;
template class GeometryLib_API Matrix<double, 4, 4>;

} // namespace GeometryLib
