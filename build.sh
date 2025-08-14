#!/bin/bash

docker build . \
    --build-arg "HTTP_PROXY=http://127.0.0.1:8118" \
    --build-arg "HTTPS_PROXY=http://127.0.0.1:8118" \
    --build-arg "NO_PROXY=localhost, 127.0.0.1" \
    --network host \
    -t xuanya \
    --build-arg CACHEBUST=$(date +%s)