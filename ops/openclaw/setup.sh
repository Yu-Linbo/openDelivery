#!/usr/bin/env bash
# Run inside the dedicated OpenDelivery runtime before starting the Gateway.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
openclaw plugins install --force --accept-capabilities ./opendelivery-tools
# OpenClaw rejects array replacement when the volume has other model IDs.
models=$(node -p 'JSON.stringify(require("./active.patch.json").models.providers.openai.models)')
openclaw config set models.providers.openai.models "$models" --strict-json --merge
node -p 'JSON.stringify({ ...require("./active.patch.json"), models: undefined })' |
  openclaw config patch --stdin
openclaw config patch --file tools.patch.json
openclaw config validate
