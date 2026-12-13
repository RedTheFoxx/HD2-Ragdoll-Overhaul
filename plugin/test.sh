#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -f -- "$tmp/stress" "$tmp/stress_rb"; rmdir "$tmp"' EXIT
{
    uv run --no-project --python 3.12 --with pefile==2024.8.26 --with unicorn==2.1.4 \
        python -B tests/integration.py "$@"
    "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -O2 tests/stress.cpp -o "$tmp/stress"
    "$tmp/stress"
    "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -O2 tests/stress_rb.cpp -o "$tmp/stress_rb"
    "$tmp/stress_rb"
} | tee tests/resultats.txt
