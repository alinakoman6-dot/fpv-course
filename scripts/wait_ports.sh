#!/usr/bin/env bash
busy() { awk 'toupper($2) ~ /:1680$/ {f=1} END{exit !f}' /proc/net/tcp /proc/net/tcp6 2>/dev/null; }
for i in $(seq 1 120); do
  busy || { echo "[wait_ports] port 5760 is free"; exit 0; }
  [ $((i % 10)) -eq 1 ] && echo "[wait_ports] port 5760 is busy, waiting..."
  sleep 1
done
echo "[wait_ports] port 5760 was not released"; exit 1
