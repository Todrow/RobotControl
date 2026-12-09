#!/usr/bin/env bash
set -euo pipefail

state=${STATE_DIRECTORY:?STATE_DIRECTORY is required}
repo="$state/source.git"
branch=${ROBOT_BRANCH:-main}
jobs=${ROBOT_BUILD_JOBS:-2}
current="$state/current"
export GIT_TERMINAL_PROMPT=0
export GIT_SSH_COMMAND='ssh -o BatchMode=yes -o ConnectTimeout=8'

log() { printf '[update] %s\n' "$*"; }

update() (
    set -euo pipefail
    git check-ref-format "refs/heads/$branch"
    [[ $jobs =~ ^[1-4]$ ]]
    if [[ ! -d $repo ]]; then git init --bare -q "$repo"; fi
    # Fetch one exact branch without changing a development checkout.
    timeout --kill-after=5s 45s git --git-dir="$repo" fetch --no-tags --depth=1 \
        "${ROBOT_REPOSITORY:?ROBOT_REPOSITORY is required}" "refs/heads/$branch"
    commit=$(git --git-dir="$repo" rev-parse --verify 'FETCH_HEAD^{commit}')
    if [[ -x $current/robot && -f $current/commit ]] && [[ $(<"$current/commit") == "$commit" ]]; then
        log "$branch at $commit is already built"
        exit 0
    fi

    tmp=$(mktemp -d "$state/update.XXXXXXXX")
    trap 'rm -rf -- "${tmp:?}"' EXIT
    mkdir "$tmp/source"
    git --git-dir="$repo" archive "$commit" | tar -xf - -C "$tmp/source"
    timeout 60s cmake -S "$tmp/source" -B "$tmp/build" \
        -DBUILD_ROBOT=ON -DBUILD_CONTROL=OFF -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    timeout --kill-after=5s 360s cmake --build "$tmp/build" --target robot --parallel "$jobs"
    timeout 10s "$tmp/build/robot" --help >/dev/null

    # Populate the inactive slot first. Rename the symlink only when it is complete.
    slot=release-a
    if [[ $(readlink "$current") == "$slot" ]]; then slot=release-b; fi
    mkdir -p "$state/$slot"
    install -m 755 "$tmp/build/robot" "$tmp/robot"
    printf '%s\n' "$commit" > "$tmp/commit"
    mv -fT "$tmp/robot" "$state/$slot/robot"
    mv -fT "$tmp/commit" "$state/$slot/commit"
    ln -s "$slot" "$tmp/current"
    mv -fT "$tmp/current" "$current"
    log "Ready: $branch at $commit"
)

# The child inherits the lock and can fail without aborting the fallback.
if [[ ${1:-} == --build ]]; then update; exit; fi

exec 9>"$state/update.lock"
flock -w 15 9
if [[ ${ROBOT_UPDATE:-1} == 0 ]]; then
    log 'Git updates are disabled'
else
    # Run as a separate script so errexit stays active inside update().
    if ! bash "$0" --build; then
        log "Could not update $branch"
    fi
fi

if [[ ! -x $current/robot ]]; then
    log 'No usable build installed'
    exit 1
fi
log "Starting the build at $(readlink "$current")"
