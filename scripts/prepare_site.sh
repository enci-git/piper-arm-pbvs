#!/usr/bin/env bash
# One-time provisioning only. Never approves a site or opens a device.
set -euo pipefail
cd "$(dirname "$0")/.."
draft=piper_ws/runtime/site.draft.yaml
[[ -f "$draft" && ! -L "$draft" ]] || { echo "Missing local draft: $draft" >&2; exit 1; }
owner=$(id -u)
group=$(id -g)
case "${1:-}" in
    --preview)
        root=$(mktemp -d)
        admin=()
        privileged=$owner
        privileged_group=$group
        echo "Preview: $root"
        ;;
    '')
        (( owner != 0 )) || { echo 'Run from the operator account without a sudo prefix.' >&2; exit 1; }
        root=''
        admin=(sudo)
        privileged=0
        privileged_group=0
        ;;
    *) echo 'Usage: ./scripts/prepare_site.sh [--preview]' >&2; exit 2 ;;
esac
policy="$root/etc/piper-pbvs"
state="$root/var/lib/piper-pbvs"
prepare() {
    local dir=$1 uid=$2 gid=$3 mode=$4
    if [[ ! -e "$dir" && ! -L "$dir" ]]; then
        "${admin[@]}" install -d -m "$mode" -o "$uid" -g "$gid" "$dir"
    fi
    [[ -d "$dir" && ! -L "$dir" && $(stat -c %u "$dir") == "$uid" ]] ||
        { echo "Unexpected directory owner or type: $dir" >&2; exit 1; }
    (( (8#$(stat -c %a "$dir") & 0022) == 0 )) ||
        { echo "Group or world writable: $dir" >&2; exit 1; }
}
prepare "$policy" "$privileged" "$privileged_group" 0755
prepare "$state" "$owner" "$group" 0700
[[ -w "$state" && -x "$state" ]] || { echo "No access to $state" >&2; exit 1; }
for file in "$policy/site.yaml" "$policy/accepted.sha256" "$state/stop.lock"; do
    if [[ -e "$file" || -L "$file" ]]; then
        echo "Existing file preserved. Stop for review: $file" >&2
        exit 1
    fi
done
# Link atomically, without replacing any file created by another operator.
tmp=$("${admin[@]}" mktemp "$policy/.site.XXXXXXXX")
trap '"${admin[@]}" unlink "$tmp"' EXIT
"${admin[@]}" install -m 0644 -o "$privileged" -g "$privileged_group" "$draft" "$tmp"
"${admin[@]}" ln -T "$tmp" "$policy/site.yaml"
cmp "$draft" "$policy/site.yaml"
stat -c '%a %U:%G %n' "$policy" "$policy/site.yaml" "$state"
echo 'Draft installed. No acceptance digest written. Motion remains blocked.'
