#!/usr/bin/env bash
# Package this C++ project with Makefile directly at the archive root.
# Run from any directory: /path/to/make_submission.sh [cpp]
set -euo pipefail
export LC_ALL=C

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if (( $# > 1 )) || [[ "${1:-cpp}" != cpp ]]; then
    echo "usage: $(basename "${BASH_SOURCE[0]}") [cpp]" >&2
    exit 2
fi

for required in Makefile src include; do
    if [[ ! -e "$project_root/$required" ]]; then
        echo "error: missing $project_root/$required" >&2
        exit 1
    fi
done

# An explicit list avoids bundling previous archives, build products, agent
# notes, prompts, or editor metadata. Named entries avoid a '.' archive member.
entries=(Makefile src include)
for optional in tests local_tests README.md LICENSE docs spec make_submission.sh; do
    if [[ -e "$project_root/$optional" ]]; then
        entries+=("$optional")
    fi
done

output="$project_root/submission.tar.gz"
archive_tmp="$(mktemp "$project_root/.submission.XXXXXX")"
trap 'rm -f "$archive_tmp"' EXIT

tar --exclude-vcs \
    --exclude='build' --exclude='bin' --exclude='.build' --exclude='target' \
    --exclude='__pycache__' --exclude='*.pyc' --exclude='*.pyo' \
    --exclude='.DS_Store' --exclude='*.dSYM' \
    -C "$project_root" -czf "$archive_tmp" "${entries[@]}"

if ! tar -tzf "$archive_tmp" | grep -x 'Makefile' >/dev/null; then
    echo "error: archive is missing its root Makefile" >&2
    exit 1
fi
# Preserve any previous archive if generation or validation fails.
mv -f "$archive_tmp" "$output"
echo "wrote $output from the C++ project root"
