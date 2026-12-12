#ifndef COLMPC_DATA_GEOMETRY_DATA_HPP_
#define COLMPC_DATA_GEOMETRY_DATA_HPP_

#include <pinocchio/multibody/geometry.hpp>
#include <stdexcept>

namespace colmpc {

struct GeometryDataWrapper {
  pinocchio::GeometryData* geometry = nullptr;

  void setGeometry(pinocchio::GeometryData* g) {
    if (geometry != nullptr && g != geometry) {
      // This is not strictly required. However, setting the geom data twice
      // might indicate a bug.
      throw std::invalid_argument("Cannot set twice geometry data.");
    }
    geometry = g;
  }
};
}  // namespace colmpc

#endif  // COLMPC_DATA_GEOMETRY_DATA_HPP_
