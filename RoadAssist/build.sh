#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
arduino-cli compile --jobs 6 -b esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,LoopCore=1,EventsCore=1 --build-path "$PWD/build" .
