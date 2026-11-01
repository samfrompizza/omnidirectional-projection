#ifndef OMNI_UI_STATS_PANEL_HPP_
#define OMNI_UI_STATS_PANEL_HPP_

#include <cstdint>
#include <string>

#include "app/pipeline.hpp"

namespace ui {

using omni::PipelineStats;

std::string format_latency(int64_t ns);

void draw_stats(const PipelineStats& stats);

}  // namespace ui

#endif  // OMNI_UI_STATS_PANEL_HPP_
