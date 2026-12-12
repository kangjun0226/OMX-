#!/usr/bin/env bash
# Render docs/src/OMX-Run-Guide.html to docs/OMX-Run-Guide.pdf with headless Chrome.
# Needs Google Chrome (or Chromium) and the Noto Sans CJK KR font.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
chrome=$(command -v google-chrome || command -v chromium || command -v chromium-browser)
profile=$(mktemp -d)
trap 'rm -rf "$profile"' EXIT

"$chrome" --headless --disable-gpu --no-sandbox --user-data-dir="$profile" \
    --no-pdf-header-footer --print-to-pdf="$here/../OMX-Run-Guide.pdf" \
    "file://$here/OMX-Run-Guide.html" 2>/dev/null
pdfinfo "$here/../OMX-Run-Guide.pdf" 2>/dev/null | grep -E '^(Pages|Page size)' || true
