#!/bin/zsh
# usage: ht.sh <car> <script> <V m/s> [time]
cd /Users/toshibkanojia/Screensavers/night-street-game
NS_SKIDPAD=1 NS_SCRIPT=$2 NS_V=$3 ./build/nightstreet --play --playcar $1 --size 320x180 --time ${4:-16} --shot /private/tmp/claude-501/-Users-toshibkanojia-Screensavers/266a864d-814f-4d11-bc0d-65fbb3684a21/scratchpad/ht.png 2>&1 | grep -E "SCRIPT|^  t " 
