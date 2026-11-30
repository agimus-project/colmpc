// Explicit instantiations declared `extern template` in free-fwddyn.hpp. They
// live in libcolmpc so that C++ users can link without the Python module.
#include "colmpc/free-fwddyn.hpp"

#include "colmpc/free-fwddyn.hxx"

namespace colmpc {
template class DifferentialActionModelFreeFwdDynamicsTpl<double>;
template class DifferentialActionDataFreeFwdDynamicsTpl<double>;
}  // namespace colmpc
