#!/bin/bash
# =============================================================================
# Open the AUV 2026 Field Manual in a browser.
#
#   ./scripts/open_manual.sh              open it
#   ./scripts/open_manual.sh --serve      serve it on localhost instead
#   ./scripts/open_manual.sh --print      just print the path, open nothing
#
# The manual is a single self-contained HTML file — no network, no assets, no
# build step. That is deliberate: you need it most at the poolside, on a laptop
# that may have nothing but a browser.
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MANUAL="$SCRIPT_DIR/../docs/manual.html"

if [ ! -f "$MANUAL" ]; then
    echo "ERROR: manual not found at $MANUAL" >&2
    echo "Expected it at docs/manual.html inside the repository." >&2
    exit 1
fi

# Resolve to an absolute path — file:// URLs must not be relative.
MANUAL="$(cd "$(dirname "$MANUAL")" && pwd)/$(basename "$MANUAL")"

MODE="open"
case "${1:-}" in
    --serve) MODE="serve" ;;
    --print) MODE="print" ;;
    -h|--help)
        sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
        exit 0
        ;;
    "") ;;
    *)
        echo "Unknown option: $1  (try --help)" >&2
        exit 1
        ;;
esac

# --- --print ----------------------------------------------------------------
if [ "$MODE" = "print" ]; then
    echo "$MANUAL"
    exit 0
fi

# --- --serve ----------------------------------------------------------------
# Useful over SSH with port forwarding, or when a browser refuses file:// URLs.
if [ "$MODE" = "serve" ]; then
    PORT="${PORT:-8000}"
    echo "Serving the manual at http://localhost:${PORT}/manual.html"
    echo "Ctrl-C to stop."
    cd "$(dirname "$MANUAL")"
    exec python3 -m http.server "$PORT" --bind 127.0.0.1
fi

# --- open in a browser ------------------------------------------------------
open_with() {
    # Detach so the script returns immediately and the browser survives it.
    "$1" "file://$MANUAL" >/dev/null 2>&1 &
    disown 2>/dev/null || true
}

# $BROWSER first (the user's explicit choice), then the platform opener, then
# whatever is actually installed.
CANDIDATES=()
[ -n "${BROWSER:-}" ] && CANDIDATES+=("$BROWSER")
CANDIDATES+=(xdg-open open sensible-browser firefox google-chrome chromium \
             chromium-browser brave-browser microsoft-edge)

for browser in "${CANDIDATES[@]}"; do
    if command -v "$browser" >/dev/null 2>&1; then
        echo "Opening the AUV 2026 Field Manual with ${browser}..."
        open_with "$browser"
        exit 0
    fi
done

# --- nothing found ----------------------------------------------------------
echo "No browser found. Open this file yourself:" >&2
echo "  file://$MANUAL" >&2
echo "" >&2
echo "Or serve it over HTTP instead:" >&2
echo "  $0 --serve" >&2
exit 1
