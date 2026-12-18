#!/usr/bin/env bash

# Restore the executable flags saved in Git after a ZIP or Windows copy.
# Run with: bash Helper_Scripts/restore_executable_permissions.sh

set -euo pipefail

script_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_root="$(git -C "$script_directory" rev-parse --show-toplevel 2>/dev/null)" || {
    echo "Error: this script must be inside the AD-EYE Git repository." >&2
    exit 1
}

restored_count=0

# Read complete filenames, including spaces and non-English letters.
while IFS= read -r -d '' entry; do
    metadata="${entry%%$'\t'*}"
    path="${entry#*$'\t'}"
    if [[ "$metadata" == 100755\ * && -f "$repository_root/$path" && ! -L "$repository_root/$path" ]]; then
        chmod +x "$repository_root/$path"
        restored_count=$((restored_count + 1))
    fi
done < <(git -C "$repository_root" ls-files --stage -z)

echo "Applied Git executable flags to $restored_count file(s)."
