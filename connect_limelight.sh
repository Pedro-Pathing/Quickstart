#!/bin/bash
set -e

HUB="192.168.43.1:5555"
CAMERA="172.29.0.1"
PORTS="5800 5801 5802 5805 5806"

adb connect "$HUB"

for PORT in $PORTS; do
    adb -s "$HUB" shell \
        "toybox nc -L -p $PORT toybox nc $CAMERA $PORT" \
        > /tmp/limelight-$PORT.log 2>&1 &

    adb -s "$HUB" forward tcp:$PORT tcp:$PORT
done

sleep 2

open -a "Google Chrome" http://localhost:5801

wait
