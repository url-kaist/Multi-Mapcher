#pragma once

#include "multi_mapcher/data_types.h"

namespace multi_mapcher {

class ConvertedDataset {
 public:
  /**
   * @brief Loads a sensor session from a converted dataset.
   * @param _input Dataset, sensor, pose, and sampling configuration.
   * @return Session metadata with lazy scan references.
   */
  SessionData load(const SessionInput& _input) const;
};

}  // namespace multi_mapcher
