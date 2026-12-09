#!/usr/bin/env bash
# Stage the latest files from the nested clones (mav_agent, ngps_flight) into this "dev" repo.
#
# Plain `git add` skips files inside a nested git repo, so new files are added by hash
# (hash-object + update-index). Each clone's own .gitignore / info/exclude decides what is included.
# Tracked files that were deleted in a clone are removed here too.
# The clones keep their own history and upstream remotes; this repo holds only a snapshot.
#
# Usage:  ./sync_repo.sh && git commit -m "..." && git push
set -euo pipefail
cd "$(dirname "$0")"

SUBREPOS=(mav_agent ngps_flight)

for d in "${SUBREPOS[@]}"; do
    git -C "$d" ls-files -co --exclude-standard -z | while IFS= read -r -d '' f; do
        p="$d/$f"
        [ -f "$p" ] || continue
        git check-ignore -q --no-index -- "$p" && continue   # top-level .gitignore wins too
        if [ -L "$p" ]; then
            h=$(readlink "$p" | tr -d '\n' | git hash-object -w --stdin)
            mode=120000
        else
            h=$(git hash-object -w -- "$p")
            if [ -x "$p" ]; then mode=100755; else mode=100644; fi
        fi
        git update-index --add --cacheinfo "$mode,$h,$p"
    done
    # Drop index entries whose file is gone or is now ignored by the clone.
    keep=$(git -C "$d" ls-files -co --exclude-standard | sed "s|^|$d/|")
    git ls-files -z -- "$d" | while IFS= read -r -d '' p; do
        if [ ! -e "$p" ] || ! grep -qxF -- "$p" <<<"$keep"; then
            git update-index --force-remove -- "$p"
        fi
    done
done

# Top-level files (fc_backups, this script, README, .gitignore) use normal git add.
git add -A -- fc_backups sync_repo.sh README.md .gitignore
git status --short
