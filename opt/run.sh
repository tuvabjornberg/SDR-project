#!/bin/bash
set -e

for distance_cm in 50 100 200 300 400 500 600; do
    ./build/transmitter --tx-serial 31993E7 --tx-channels 2 --input 50 "$@" &
    TX_PID=$!

    sleep 3

    ./build/receiver --rx-serial 31993F0 --rx-channels 2 --label "${distance_cm}cm" --input 50 "$@"

    wait "$TX_PID"
done