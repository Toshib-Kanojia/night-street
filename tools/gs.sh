#!/bin/sh
# gs.sh <script> [size]: run a garage contact-sheet script (see tools/gsheet.py, src/garagesheet.mm)
cd "$(dirname "$0")/.." && NS_GARAGE=1 NS_GSHEET="$1" ./build/nightstreet --shot x --size "${2:-480x300}" 2>&1 | grep -E "wrote|FAILED|^key|^garage:|^time"
