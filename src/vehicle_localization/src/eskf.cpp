#include <type_traits>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "vehicle_localization/eskf.hpp"

#include "eskf_codegen.h"
#include "measurements_codegen.h"

namespace vehicle_localization {
static_assert(std::is_same_v<ESKF::Scalar, casadi_real>,
              "Eigen and CasADi scalar types must match");

} // namespace vehicle_localization
