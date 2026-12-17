// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "core/dbw_logic.h"

#include "core/tick_data.h"

namespace mitt::core {

TickOutputs DbwLogic::Update(const TickInputs& /*in*/) {
  // Stage 1: no decision blocks, so the default value -- the safe output (see the header).
  return TickOutputs{};
}

}  // namespace mitt::core
