// Explicit instantiation declared `extern template` in multibody.hpp. It lives
// in libcolmpc so that C++ users can link without the Python module.
#include "colmpc/multibody.hpp"

namespace colmpc {
template class StateMultibodyTpl<double>;
}  // namespace colmpc
