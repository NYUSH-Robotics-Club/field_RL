#!/bin/sh
set -eu
export PATH="$HOME/.local/share/rm-sim:$HOME/.local/bin:$PATH"
cd "$(dirname "$0")"
if ! command -v uv >/dev/null 2>&1; then
  echo "Install uv first: https://docs.astral.sh/uv/getting-started/installation/"
  exit 1
fi
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
exec uv run --locked --python 3.12 python -B tools/preflight.py "$@"
