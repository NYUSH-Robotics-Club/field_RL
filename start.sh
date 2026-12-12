#!/bin/sh
set -eu
cd "$(dirname "$0")"
export PATH="$HOME/.local/share/rm-sim:$HOME/.local/bin:$PATH"
export UV_PROJECT_ENVIRONMENT=".venv-$(uname -s)"
if ! command -v uv >/dev/null 2>&1; then
  echo "Install uv first: https://docs.astral.sh/uv/getting-started/installation/"
  exit 1
fi
exec uv run --locked --python 3.12 python -B server.py "$@"
