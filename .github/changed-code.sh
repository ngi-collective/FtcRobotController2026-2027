#!/usr/bin/env bash
# Prints code=false when a pull request changes only Markdown, code=true otherwise.
# Needs a checkout of the PR's merge commit with fetch-depth 2: its first parent is the base.
# Markdown under res/ is packaged into the APK, so it counts as code.
set -euo pipefail

if [[ "${GITHUB_EVENT_NAME:-}" != pull_request ]]; then
  echo "code=true"
  exit
fi

# --no-renames, so that renaming a source file to .md still lists the source file.
files="$(git diff --name-only --no-renames HEAD^1 HEAD)"
if [[ -n "$files" ]] && ! grep -qE '(^|/)res/' <<< "$files" && ! grep -qvE '\.md$' <<< "$files"; then
  echo "code=false"
else
  echo "code=true"
fi
