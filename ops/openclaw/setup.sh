#!/usr/bin/env bash
# Run inside the dedicated OpenDelivery runtime before starting the Gateway.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
openclaw plugins install --force --accept-capabilities ./opendelivery-tools
openclaw config patch --file active.patch.json
openclaw config patch --file tools.patch.json
openclaw config validate
