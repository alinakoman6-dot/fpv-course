#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
[ $# -lt 1 ] && { echo "usage: $0 NAME"; exit 2; }
gz service -s "/world/$WORLD_NAME/remove" --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
  --timeout 3000 --req "name: \"$1\" type: MODEL"
