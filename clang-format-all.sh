#!/bin/bash
# Shows the clang-format changes needed for the lines changed since the base
# commit (default: the root commit, i.e. the whole tree). Exits 1 if any.
#
# GIT_CLANG_FORMAT and CLANG_FORMAT select the tools, for example
#   GIT_CLANG_FORMAT=git-clang-format-18 CLANG_FORMAT=clang-format-18 ./clang-format-all.sh
# CI uses clang-format 18; other versions format some constructs differently.

base_hash=$1
if [ "$base_hash" == "" ]; then
    base_hash=$(git rev-list --max-parents=0 HEAD)
fi

git_clang_format=${GIT_CLANG_FORMAT:-git-clang-format}
binary_args=()
if [ -n "$CLANG_FORMAT" ]; then
    binary_args=(--binary "$CLANG_FORMAT")
fi

source_patch=$("$git_clang_format" "${binary_args[@]}" --diff --commit "$base_hash")
status=$?
# 0: nothing to change or a diff (depending on the version), 1: a diff, other: error
if [ $status -gt 1 ]; then
    echo "$source_patch"
    echo "$git_clang_format failed with exit code $status" >&2
    exit $status
fi
[ "$source_patch" = "no modified files to format" ] && exit 0
[ "$source_patch" = "clang-format did not modify any files" ] && exit 0

printf "\033[1mYou have introduced coding style breakages, suggested changes:\033[0m\n\n"

echo "$source_patch" | colordiff
exit 1
