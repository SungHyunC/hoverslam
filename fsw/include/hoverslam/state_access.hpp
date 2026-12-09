#pragma once

// Forward declaration of the replica state registry's accessor (docs/fdir.md section 5.3):
// every class that carries state from one cycle to the next befriends it, so the state
// digest serialises its fields one by one (fsw/src/replica.cpp).

namespace hoverslam {

struct StateAccess;

}  // namespace hoverslam
