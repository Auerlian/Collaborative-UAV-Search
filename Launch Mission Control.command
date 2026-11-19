#!/bin/zsh
# Double-click on macOS to open Mission Control on http://127.0.0.1:8765.
cd -- "${0:A:h}"
exec python3 mission_server.py --open "$@"
