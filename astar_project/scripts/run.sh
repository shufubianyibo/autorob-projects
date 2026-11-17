#!/usr/bin/env sh
set -eu

if [ "$#" -ne 1 ] || [ ! -x "$1" ]; then
    echo "runtime executable is missing or not executable" >&2
    exit 1
fi

exec "$1"
