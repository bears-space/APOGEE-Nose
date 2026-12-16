#!/usr/bin/env bash

PORT="${1:-/dev/ttyACM0}"

export ESPTOOL_OPEN_PORT_ATTEMPTS=0

echo "Waiting for ESP32-S3 on $PORT..."
echo "Plug in or reset the ESP now."

while true; do
    if python -m esptool \
        --chip esp32s3 \
        --port "$PORT" \
        --before usb-reset \
        --after no-reset \
        --no-stub \
        flash-id; then

        echo "SUCCESS: ESP32-S3 is in download mode."
        break
    fi

    sleep 0.05
done
