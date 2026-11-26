#include "ui/stats_panel.hpp"

#include <imgui.h>

#include <cstdio>

namespace ui {

std::string format_latency(int64_t ns) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.2f ms",
                static_cast<double>(ns) / 1e6);
  return std::string(buffer);
}

void draw_stats(const PipelineStats& stats) {
  ImGui::Separator();
  ImGui::Text("Stats");
  ImGui::Text("fps decoded / processed / shown: %.1f / %.1f / %.1f", stats.fps,
              stats.processed_fps, stats.presented_fps);
  ImGui::Text("frames %llu / %llu / %llu, cycle %llu",
              static_cast<unsigned long long>(stats.decoded),
              static_cast<unsigned long long>(stats.processed),
              static_cast<unsigned long long>(stats.presented),
              static_cast<unsigned long long>(stats.cycle));
  ImGui::Text("decoder: %s", stats.hardware_decoder ? "VAAPI" : "SW");

  if (ImGui::BeginTable("latency", 3,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    ImGui::TableSetupColumn("stage");
    ImGui::TableSetupColumn("p50");
    ImGui::TableSetupColumn("p95");
    ImGui::TableHeadersRow();

    const struct {
      const char* name;
      int64_t p50;
      int64_t p95;
    } rows[] = {
        {"queue", stats.queue_p50_ns, stats.queue_p95_ns},
        {"map rebuild", stats.rebuild_p50_ns, stats.rebuild_p95_ns},
        {"decode", stats.decode_p50_ns, stats.decode_p95_ns},
        {"process (all)", stats.project_p50_ns, stats.project_p95_ns},
        {"ArUco + pose", stats.detect_p50_ns, stats.detect_p95_ns},
        {"target tracking", stats.tracking_p50_ns, stats.tracking_p95_ns},
        {"upload", stats.upload_p50_ns, stats.upload_p95_ns},
        {"render", stats.render_p50_ns, stats.render_p95_ns},
        {"total", stats.total_p50_ns, stats.total_p95_ns},
    };
    for (const auto& row : rows) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(row.name);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(format_latency(row.p50).c_str());
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(format_latency(row.p95).c_str());
    }
    ImGui::EndTable();
  }

  ImGui::Text("dropped packets: %zu", stats.dropped_packets);
  ImGui::Text("dropped decoded/results: %zu", stats.dropped_frames);
  ImGui::Text("dropped pool: %zu", stats.dropped_pool);
}

}  // namespace ui
