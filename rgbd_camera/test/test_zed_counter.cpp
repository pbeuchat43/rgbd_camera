// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include "../src/zed_uvc.hpp"
#include <stdexcept>
using namespace rgbd_camera;

int main() {
  ZedCounter counter;
  auto a=counter.advance({0xfffffffeu,0xfff00000u,100},30);
  auto b=counter.advance({1,0xfff00000u+15000000u,100000100},30);
  if (b.sequence-a.sequence!=3 || b.device_ns-a.device_ns!=100000000) return 1;
  // Captured 720p30 PVA transition: two periods and a three-count kernel gap.
  ZedCounter transport;
  transport.advance({127,642483347,1000000000},30);
  const auto proven=transport.advance({130,652483987,1066774000},30);
  if (proven.sequence!=130 || transport.cadence_disagreements()!=1) return 2;
  try { transport.advance({133,662484627,1266774000},30); return 3; } catch (const std::runtime_error&) {}
  try { counter.advance({0,0,100000101},30); } catch (const std::runtime_error&) { return 0; }
  return 2;
}
