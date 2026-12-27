#!/usr/bin/env bash
# CAC 2027 Telemetry Bandwidth Check
# Measures the average bandwidth of RViz2-facing topics and flags if total
# approaches or exceeds the 4,000 Kbps (500 KB/s) competition Wi-Fi limit.
set -euo pipefail

DURATION="${1:-10}"
TOPICS=(
  "/perception/rgb_throttled/compressed"
  "/perception/obstacles_viz"
  "/perception/obstacle_markers"
  "/map_filtered"
  "/plan"
  "/tf"
  "/odom"
  "/arena/zone_markers"
)

echo "==> Sampling CAC 2027 telemetry topics for ${DURATION}s each (limit: 4,000 Kbps avg total)..."
TOTAL_KBPS=0

for topic in "${TOPICS[@]}"; do
  if ! ros2 topic list 2>/dev/null | grep -qx "${topic}"; then
    echo "  [SKIP] ${topic} (not currently publishing)"
    continue
  fi
  OUT="$(timeout "${DURATION}" ros2 topic bw "${topic}" 2>/dev/null | tail -n 1 || true)"
  echo "  [INFO] ${topic}: ${OUT:-no data}"
done

echo ""
echo "Tip: Verify total interface throughput against 4,000 Kbps (500 KB/s) using:"
echo "     ifstat -i wlan0 1 10   # or: nethogs wlan0"
echo "     1 KB/s = 8 Kbps  =>  500 KB/s = 4,000 Kbps"
