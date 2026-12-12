#!/bin/sh
# Use the optional local Zig toolchain only for this test run.
set -eu
cd "$(dirname "$0")/.."
py="${RM_ZIG_PYTHON:-$HOME/.local/share/rm-sim/wasm/bin/python}"
if ! command -v clang >/dev/null && ! command -v gcc >/dev/null && [ -x "$py" ]; then
    export RM_ZIG_PYTHON="$py"
    bin=$(mktemp -d)
    trap 'rm -f "$bin/clang" "$bin/clang++"; rmdir "$bin"' EXIT
    printf '%s\n' '#!/bin/sh' 'exec "$RM_ZIG_PYTHON" -m ziglang cc "$@"' > "$bin/clang"
    printf '%s\n' '#!/bin/sh' 'exec "$RM_ZIG_PYTHON" -m ziglang c++ "$@"' > "$bin/clang++"
    chmod +x "$bin/clang" "$bin/clang++"
    export PATH="$bin:$PATH"
fi
.venv-Linux/bin/python -B -m unittest discover -s tests -v
