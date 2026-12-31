#pragma once
#include <string>

#include <map_localization/localizer.h>

namespace map_localization {
// Reads config/localization.yaml. Unknown keys are errors: a typo must not go unnoticed.
bool loadConfig(const std::string& file, MapConfig& map, LocalizerConfig& config, std::string& error);
}
