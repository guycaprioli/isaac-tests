#!/bin/bash
# Starts, stops or shows the review page (review/review-server-v1.py) as a systemd --user
# service (unit review/isaac-review.service), falling back to nohup when systemd --user is
# not available. No sudo. Usage:
#   review/run.sh            # install the unit, enable --now, print the URL
#   review/run.sh stop       # disable --now (or kill the nohup process)
#   review/run.sh status     # unit status and the URL
#   review/run.sh restart
#   review/run.sh foreground # run in this terminal (Ctrl-C stops it)
set -u
here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
repo="$(dirname "$here")"
unit=isaac-review.service
port=8787
pidfile="$here/server.pid"
logfile="$here/server.log"

ip="$(tailscale ip -4 2>/dev/null | head -n1)"
url="http://${ip:-<tailscale-ip>}:$port/"

have_systemd() { systemctl --user show-environment >/dev/null 2>&1; }

install_unit() {
  mkdir -p "$HOME/.config/systemd/user"
  # the committed unit says %h/code/isaac-tests; point it at this checkout
  sed "s|%h/code/isaac-tests|$repo|g" "$here/$unit" > "$HOME/.config/systemd/user/$unit"
  systemctl --user daemon-reload
}

linger_note() {
  if [ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" != "yes" ]; then
    echo "note: lingering is off, so the service stops when $USER logs out of the desktop;"
    echo "      the owner can run once:  loginctl enable-linger $USER   (needs a password)"
  fi
}

case "${1:-start}" in
  start)
    if [ -z "$ip" ]; then echo "no Tailscale IPv4 address (tailscale ip -4); the page binds to the tailnet only, not starting" >&2; exit 3; fi
    if have_systemd; then
      install_unit
      systemctl --user enable --now "$unit"
      sleep 1
      systemctl --user --no-pager --lines=3 status "$unit" || true
      linger_note
    else
      if [ -f "$pidfile" ] && kill -0 "$(cat "$pidfile")" 2>/dev/null; then echo "already running (pid $(cat "$pidfile"))"; else
        nohup /usr/bin/python3 "$here/review-server-v1.py" --port "$port" >>"$logfile" 2>&1 &
        echo $! > "$pidfile"; echo "started with nohup, pid $!, log $logfile (no systemd --user here)"
      fi
    fi
    echo "RESULT review page: $url  (Tailscale only; feedback -> review/feedback.jsonl and GitHub issues)"
    ;;
  stop)
    if have_systemd && systemctl --user is-enabled "$unit" >/dev/null 2>&1; then systemctl --user disable --now "$unit"; echo "stopped and disabled $unit"; fi
    if [ -f "$pidfile" ]; then kill "$(cat "$pidfile")" 2>/dev/null && echo "killed pid $(cat "$pidfile")"; rm -f "$pidfile"; fi
    ;;
  restart)
    if have_systemd; then install_unit; systemctl --user restart "$unit"; systemctl --user --no-pager --lines=3 status "$unit" || true; else "$0" stop; "$0" start; fi
    echo "RESULT review page: $url"
    ;;
  status)
    if have_systemd; then systemctl --user --no-pager --lines=5 status "$unit" || true; linger_note; fi
    if [ -f "$pidfile" ]; then echo "nohup pid $(cat "$pidfile"): $(kill -0 "$(cat "$pidfile")" 2>/dev/null && echo running || echo dead)"; fi
    echo "URL: $url"
    ;;
  foreground)
    exec /usr/bin/python3 "$here/review-server-v1.py" --port "$port"
    ;;
  *)
    echo "usage: $0 [start|stop|restart|status|foreground]" >&2; exit 2
    ;;
esac
