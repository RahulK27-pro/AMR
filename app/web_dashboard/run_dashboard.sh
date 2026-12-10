#!/usr/bin/env bash
set -e

# Prepend x86_64 Node & npm toolchain only if installed on host
if [ -d "$HOME/node-v20.18.0-linux-x64/bin" ]; then
  export PATH="$HOME/node-v20.18.0-linux-x64/bin:$PATH"
fi

cd "$(dirname "$0")"

if ! command -v node >/dev/null 2>&1 || ! command -v npm >/dev/null 2>&1; then
  echo "ERROR: node/npm not found in PATH (arch: $(uname -m))." >&2
  echo "Hint: When running headless on Raspberry Pi, Vite dev server is not needed —" >&2
  echo "      use bridge_server.py to serve the prebuilt static dist/ directly." >&2
  exit 1
fi

echo "Arch:       $(uname -m)"
echo "Using Node: $(command -v node) ($(node -v))"
echo "Using npm:  $(command -v npm) ($(npm -v))"
echo "Starting AMR Control Dashboard dev server on http://0.0.0.0:5173 ..."
echo "Hint: When headless on Raspberry Pi, use bridge_server.py static dist/ instead of Vite dev."

npm run dev -- --host 0.0.0.0
