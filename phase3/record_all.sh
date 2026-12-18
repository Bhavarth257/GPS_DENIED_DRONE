#!/bin/bash
# Record every validation building that has no recording yet, one after another (visible simulator).
D=$(cd "$(dirname "$0")" && pwd); cd $D
for n in "$@"; do [ -f bags/$n/metadata.yaml ] && [ -s bags/$n/metadata.yaml ] && continue; ./record_flight.sh $n > record_$n.log 2>&1; done
