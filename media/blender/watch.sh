# Sourced by make_3d.sh. run_watched <stall-seconds> <log> <command...>: runs the command with its
# output in <log> (and shown as it comes), and stops it when it writes nothing for <stall-seconds>.
# A Blender that Windows ends under WSL leaves its launcher waiting for ever with no output; this
# turns that into an error. Returns the command's exit code, or 1 after a stall. It ends only the
# process it started, by its PID.
run_watched() {
  local stall="$1" log="$2" pid tailer rc=0 age
  shift 2
  : > "$log"
  "$@" >> "$log" 2>&1 &
  pid=$!
  tail -n +1 -f --pid="$pid" "$log" &
  tailer=$!
  while kill -0 "$pid" 2>/dev/null; do
    sleep 5
    age=$(( $(date +%s) - $(stat -c %Y "$log") ))
    if [ "$age" -ge "$stall" ] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null
      wait "$pid" 2>/dev/null
      wait "$tailer" 2>/dev/null
      echo "run_watched: no output for ${age} s from $1 (PID $pid); stopped it. See $log." >&2
      echo "run_watched: if this was Blender under WSL, check on the Windows side that its blender.exe has ended." >&2
      return 1
    fi
  done
  wait "$pid" || rc=$?
  wait "$tailer" 2>/dev/null
  return "$rc"
}
