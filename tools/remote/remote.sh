#!/usr/bin/env bash
# Run a make target on a remote heavy-build VM instead of
# this box: the working tree as it is now (uncommitted changes included) is
# copied to $PS2EMU_REMOTE_DIR, `docker compose run --rm build make <target>`
# runs there under the shared heavy-build lock, the log streams here, and
# every file the run wrote under runs/ is copied back into runs/.
#
#   tools/remote/remote.sh [options] <target> [MAKE ARGS...]
#   tools/remote/remote.sh quick LEDGER_JOBS=16 REGRESS_JOBS=16
#
# Options:
#   -H, --host USER@HOST   the VM (default: $PS2EMU_REMOTE)
#   --runs PATH            also send this file or directory under runs/ (repeatable;
#                          e.g. runs/bench/gow21200.state for a bench)
#   --roms                 send the ROMs the VM lacks (by name and size) and stop.
#                          LAN only: ROMs never go through git or any other service
#   --service NAME         compose service (build, win, ps2dev; default build)
#   --sync-only            copy the tree and stop
#   --no-pull              do not copy runs/ results back
#
# The tree sent is git's view of it: tracked files (submodules included) plus
# untracked files that are not ignored, so build/, runs/ and roms/ never go.
# Only files whose size or mtime changed since the last sync are sent, and
# files from an earlier sync that are gone here are deleted there (only those:
# nothing else under the remote directory is ever removed). Docker runs as
# the VM's user `runner`; this script needs only ssh and tar (Git Bash has
# both; no rsync).
set -euo pipefail

host=${PS2EMU_REMOTE:-}
dir=${PS2EMU_REMOTE_DIR:-/srv/ps2emu}
lock=${PS2EMU_REMOTE_LOCK:-/srv/locks/heavy.lock}
service=build
runs=()
roms=0 sync_only=0 pull=1

while [ $# -gt 0 ]; do
  case $1 in
    -H|--host) host=$2; shift 2 ;;
    --runs) runs+=("$2"); shift 2 ;;
    --roms) roms=1; shift ;;
    --service) service=$2; shift 2 ;;
    --sync-only) sync_only=1; shift ;;
    --no-pull) pull=0; shift ;;
    -h|--help) sed -n '2,/^set -e/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
    -*) echo "remote.sh: unknown option $1" >&2; exit 2 ;;
    *) break ;;
  esac
done
[ -n "$host" ] || { echo "remote.sh: no host (-H USER@HOST or PS2EMU_REMOTE)" >&2; exit 2; }
if [ $roms = 0 ] && [ $sync_only = 0 ] && [ $# = 0 ]; then
  echo "remote.sh: no make target" >&2; exit 2
fi

cd "$(git rev-parse --show-toplevel)"
ssh_() { ssh -o BatchMode=yes -o ConnectTimeout=10 "$host" "$@"; }
q() { printf '%q ' "$@"; }   # quote words for the remote shell

# --- ROMs: by name and size, then stop. ---
if [ $roms = 1 ]; then
  ssh_ "mkdir -p $(q "$dir/roms") && cd $(q "$dir/roms") && find . -maxdepth 1 -type f -printf '%f\t%s\n'" \
    | sort > /tmp/remote-roms.$$
  (cd roms && find . -maxdepth 1 -type f -printf '%f\t%s\n') | sort > /tmp/local-roms.$$
  comm -23 /tmp/local-roms.$$ /tmp/remote-roms.$$ | cut -f1 > /tmp/send-roms.$$
  rm -f /tmp/remote-roms.$$ /tmp/local-roms.$$
  n=$(wc -l < /tmp/send-roms.$$)
  if [ "$n" = 0 ]; then echo "remote.sh: the VM has every ROM"; rm -f /tmp/send-roms.$$; exit 0; fi
  echo "remote.sh: sending $n ROM(s), $(cd roms && tr '\n' '\0' < /tmp/send-roms.$$ | xargs -0 du -ch | tail -1 | cut -f1)"
  # Into a temporary name first, so an interrupted copy never looks complete.
  tar -C roms -cf - -T /tmp/send-roms.$$ \
    | ssh_ "cd $(q "$dir/roms") && mkdir -p .incoming && tar -C .incoming -xf - && mv -f .incoming/* . && rmdir .incoming"
  rm -f /tmp/send-roms.$$
  exit 0
fi

# --- The tree: send what changed since the last sync. ---
man=$(mktemp)
trap 'rm -f "$man" "$man".*' EXIT
{ git ls-files -z --recurse-submodules; git ls-files -z -o --exclude-standard; } \
  | { xargs -0 stat -c '%n	%s	%Y' 2>/dev/null || true; } | LC_ALL=C sort -u > "$man"   # deleted-but-tracked files drop out here (xargs then exits 123)
# The VM's files as they are now, not as last sent: a remote run that rewrote
# a tracked file (make sweep -> COMPAT.md, ledger --record) is sent again.
ssh_ "cd $(q "$dir") 2>/dev/null && cut -f1 .remote-manifest 2>/dev/null | tr '\\n' '\\0' |
      xargs -0 -r stat -c '%n	%s	%Y' 2>/dev/null || true" | LC_ALL=C sort -u > "$man.old"
LC_ALL=C comm -23 "$man" "$man.old" | cut -f1 > "$man.send"
cut -f1 "$man" > "$man.names"; cut -f1 "$man.old" > "$man.oldnames"
LC_ALL=C comm -23 "$man.oldnames" "$man.names" > "$man.gone"
echo "remote.sh: $host:$dir: sending $(wc -l < "$man.send") file(s), deleting $(wc -l < "$man.gone")"
tar -cf - -T "$man.send" | ssh_ "mkdir -p $(q "$dir") && cd $(q "$dir") && tar -xf -"
if [ -s "$man.gone" ]; then
  tr '\n' '\0' < "$man.gone" | ssh_ "cd $(q "$dir") && xargs -0 rm -f --"
fi
ssh_ "cat > $(q "$dir/.remote-manifest")" < "$man"

for r in ${runs[@]+"${runs[@]}"}; do
  case $r in runs/*) ;; *) echo "remote.sh: --runs $r is not under runs/" >&2; exit 2 ;; esac
  echo "remote.sh: sending $r"
  tar -cf - "$r" | ssh_ "cd $(q "$dir") && tar -xf -"
done
[ $sync_only = 0 ] || exit 0

# --- The run, under the shared lock. ---
target=$1; shift
stamp=$(date +%Y%m%d-%H%M%S)
mkdir -p runs/remote
log=runs/remote/$stamp-$target.log
remote_cmd="set -o pipefail; cd $(q "$dir") && mkdir -p runs && touch .run-start &&
echo \"remote.sh: \$(hostname): \$(nproc) CPUs, \$(free -g | awk '/^Mem:/ {print \$7}') GB available\" &&
exec 9>$(q "$lock") &&
{ flock -n 9 || { echo 'remote.sh: waiting for the heavy-build lock'; flock 9; }; } &&
docker compose run --rm -T $(q "$service") make $(q "$target" "$@")"
echo "remote.sh: make $target $* on $host (log $log)"
set +e
ssh_ "bash -c $(q "$remote_cmd")" 2>&1 | tee "$log"
status=${PIPESTATUS[0]}
set -e

# --- Results: every file under runs/ the run wrote. ---
if [ $pull = 1 ]; then
  ssh_ "cd $(q "$dir") && find runs -type f -newer .run-start -print0 | tar --null -cf - -T -" | tar -xf -
  echo "remote.sh: results copied back into runs/"
fi
echo "remote.sh: make $target exited $status"
exit "$status"
