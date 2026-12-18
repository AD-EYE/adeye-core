#!/usr/bin/env bash
# Carry the common repository's pure-pursuit fix through adeye-core.
set -euo pipefail

usage() {
    printf '%s\n' \
        'Usage: bash Helper_Scripts/autoware_pure_pursuit_fix.sh [check|apply|undo] [COMMON_DIRECTORY]' \
        '' \
        'check  Show whether the source fix is ready, applied, or does not match.' \
        'apply  Apply the fix, or leave it alone if already applied.' \
        'undo   Reverse the fix, or leave it alone if not applied.' \
        '' \
        'The default folder is adeye-core/autoware.ai/src/autoware/common.' \
        'The patch comes from AD-EYE/common commit 44f477b.' \
        'This changes source files only. No commit, pull, build or launch is run.'
}

fail() {
    printf 'Error: %s\n' "$1" >&2
    exit 2
}

action=${1:-check}
if [[ $action == --help || $action == -h ]]; then
    usage
    exit 0
fi
if (( $# > 2 )); then usage >&2; exit 2; fi
case $action in check|apply|undo) ;; *) usage >&2; exit 2 ;; esac

command -v git >/dev/null 2>&1 || fail 'Git is not installed or is not on PATH.'
script_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repository_root="$(cd -- "$script_directory/.." && pwd -P)"
patch_file="$script_directory/autoware_patches/pure_pursuit_empty_path.patch"
source_directory=${2:-"$repository_root/autoware.ai/src/autoware/common"}
[[ -f $patch_file ]] || fail "Patch file is missing: $patch_file"
[[ -d $source_directory ]] || fail "Autoware common folder is missing: $source_directory"
common_root="$(cd -- "$source_directory" && pwd -P)"
git_root="$(git -C "$common_root" rev-parse --show-toplevel 2>/dev/null)" || \
    fail 'The common folder is not a Git checkout.'
# Resolve both paths so a surrounding adeye-core repository cannot be mistaken for common.
git_root="$(cd -- "$git_root" && pwd -P)"
[[ $git_root == "$common_root" ]] || fail 'Choose the root of the common Git checkout, not a folder inside the outer repository.'

paths=(
    waypoint_follower/CMakeLists.txt
    waypoint_follower/nodes/pure_pursuit/pure_pursuit_core.cpp
    waypoint_follower/test/test_pure_pursuit_path_regression.py
    waypoint_follower/test/src/pure_pursuit_path_regression.cpp.in
)
[[ -f $common_root/${paths[0]} && -f $common_root/${paths[1]} ]] || \
    fail 'This checkout does not contain the expected waypoint_follower source files.'
unmerged="$(git -C "$common_root" ls-files --unmerged -- "${paths[@]}")"
[[ -z $unmerged ]] || fail 'One of the four patch files has an unresolved Git merge.'

added_files_match() {
    local line patch_path='' expected_blob actual_blob checked=0
    while IFS= read -r line; do
        case $line in
            diff\ --git\ a/*) patch_path=${line##* b/} ;;
            index\ 0000000000000000000000000000000000000000..*)
                expected_blob=${line##*..}
                expected_blob=${expected_blob%% *}
                [[ -f $common_root/$patch_path && ! -L $common_root/$patch_path ]] || return 1
                actual_blob=$(git -C "$common_root" hash-object --path="$patch_path" -- "$patch_path") || return 1
                [[ $actual_blob == "$expected_blob" ]] || return 1
                checked=$((checked + 1))
                ;;
        esac
    done < "$patch_file"
    [[ $checked == 2 ]]
}

patch_state() {
    if git -C "$common_root" apply --check "$patch_file" >/dev/null 2>&1; then
        printf 'READY'
    # Git can allow deleting an edited new file; check both added tests ourselves.
    elif git -C "$common_root" apply --reverse --check "$patch_file" >/dev/null 2>&1 && added_files_match; then
        printf 'APPLIED'
    else
        printf 'DIFFERENT'
    fi
}

state=$(patch_state)
printf 'Autoware common: %s\nState: %s\n' "$common_root" "$state"
if [[ $state == DIFFERENT ]]; then
    fail 'The four files do not match the complete fix or its original version. Nothing was changed.'
fi
case $action in
    check)
        if [[ $state == READY ]]; then
            printf 'The source fix is ready to apply.\n'
        else
            printf 'The source fix is already applied.\n'
        fi
        printf 'This checks source files, not the installed program.\n'
        ;;
    apply)
        if [[ $state == APPLIED ]]; then
            printf 'Already applied; source files were left unchanged.\n'
        else
            git -C "$common_root" apply "$patch_file"
            [[ $(patch_state) == APPLIED ]] || fail 'Could not confirm the applied source fix.'
            printf 'Applied the source fix.\n'
        fi
        printf 'Rebuild waypoint_follower, then source Autoware install/setup.bash.\n'
        ;;
    undo)
        if [[ $state == READY ]]; then
            printf 'Not applied; source files were left unchanged.\n'
        else
            git -C "$common_root" apply --reverse "$patch_file"
            [[ $(patch_state) == READY ]] || fail 'Could not confirm the source rollback.'
            printf 'Undid the source fix.\n'
        fi
        printf 'Rebuild waypoint_follower, then source Autoware install/setup.bash.\n'
        ;;
esac
