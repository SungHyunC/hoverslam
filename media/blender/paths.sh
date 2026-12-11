# Sourced by make_3d.sh and overview_3d.sh: the folder paths their removals depend on, resolved
# before anything is removed. Each function prints nothing and fails when a path cannot be
# resolved, and the callers stop then, so no removal runs on an empty or unresolved path.

# canonical_dir <path>: makes the folder if needed and prints its physical absolute path, every
# symbolic link resolved (cd -P, pwd -P). Fails on an empty path, a folder that cannot be made or
# entered, or a result that is not an absolute path below /.
canonical_dir() {
  local d
  [ -n "${1:-}" ] || return 1
  mkdir -p -- "$1" || return 1
  d="$(cd -P -- "$1" && pwd -P)" || return 1
  case "$d" in /?*) printf '%s\n' "$d" ;; *) return 1 ;; esac
}

# own_work <script> <work>: <work> is a folder under the canonical $MEDIA_CACHE that the script
# empties. Prints it when it resolves to itself, so no link anywhere in it leads the removal
# elsewhere; refuses otherwise.
own_work() {
  local d
  d="$(canonical_dir "$2")" || { echo "$1: cannot resolve the work folder $2" >&2; return 1; }
  [ "$d" = "$2" ] || { echo "$1: the work folder $2 is a link to $d; refusing to empty it" >&2; return 1; }
  printf '%s\n' "$d"
}

# outside <script> <out> <work>: both canonical. Refuses an --out that is <work> or inside it.
outside() {
  case "$2/" in
    "$3"/*) echo "$1: --out $2 is inside the work folder $3, which this script empties" >&2; return 1 ;;
  esac
}
