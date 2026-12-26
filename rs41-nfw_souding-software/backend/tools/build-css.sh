#!/bin/sh
# Rebuild static/vendor/tailwind/tailwind.css. Run it after using a Tailwind class that
# the page did not use before: only classes found in the sources end up in the file.
set -eu
cd "$(dirname "$0")/.."
printf '@tailwind base;\n@tailwind components;\n@tailwind utilities;\n' |
  npx --yes tailwindcss@3.4.17 --input - --minify \
    --content './static/index.html,./static/app.js,./static/flasher.js,./static/ui/*.js' \
    --output static/vendor/tailwind/tailwind.css
