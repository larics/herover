#!/usr/bin/env bash
# Look up every herover in robots.yaml by name (herover-<id>.local, mDNS) and
# write its current IP into that robot's `host:` line.
#
#   scripts/update_robot_ips.sh            write this copy's config/robots.yaml
#   scripts/update_robot_ips.sh -n         only show what would change
#   scripts/update_robot_ips.sh -f FILE    another file
#
# Run it where the bridge runs, e.g. inside the Docker container, with the
# laptop on the robots' WiFi. It asks the network for the names itself, so it
# needs no avahi, but a container must use host networking (--network host).
# Robots that are not found keep their current host. It only looks names up
# and pings; it sends no commands to the robots. Restart cmd_vel_bridge
# afterwards, which reads the file only at startup.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

file=$REPO/config/robots.yaml dry_run=0
usage() { sed -n '2,14s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; }
while getopts 'f:nh' opt; do
  case $opt in
    f) file=$OPTARG ;;
    n) dry_run=1 ;;
    h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

cat "$file" > "$tmp/old" || { echo "cannot read $file" >&2; exit 2; }

# One "<id> <host>" line per robot that is not commented out.
list_robots() {
  awk '
    /^[[:space:]]*#/ { next }
    /^[[:space:]]*-/ { id = "" }
    /^[[:space:]]*(-[[:space:]]+)?id:[[:space:]]*[0-9]+/ {
      match($0, /[0-9]+/); id = substr($0, RSTART, RLENGTH)
    }
    id != "" && /^[[:space:]]*(-[[:space:]]+)?host:/ {
      sub(/^[^:]*:[[:space:]]*/, ""); sub(/[[:space:]#].*$/, ""); print id, $0; id = ""
    }' "$tmp/old"
}
robots=$(list_robots)
[ -n "$robots" ] || { echo "no robots with an id and a host in $file" >&2; exit 2; }

# Print "<id> <ip>" for every given id that answers as herover-<id>.local.
# Queries go out on every interface; replies may come back directly or as
# multicast, so both are listened for. Arguments: "<own ips>" id...
lookup() {
  python3 - "$@" <<'PY'
import select
import socket
import struct
import sys
import time

GROUP, PORT = '224.0.0.251', 5353
WAIT_S, RETRY_S = 4.0, 1.0


def read_name(d, i):
    labels, end = [], None
    for _ in range(64):
        n = d[i]
        if n == 0:
            return '.'.join(labels).lower(), end or i + 1
        if n & 0xC0 == 0xC0:
            end = end or i + 2
            i = (n & 0x3F) << 8 | d[i + 1]
        else:
            labels.append(d[i + 1:i + 1 + n].decode('ascii', 'replace'))
            i += n + 1
    raise ValueError('bad name')


def a_records(d):
    _, flags, qd, an, ns, ar = struct.unpack('>6H', d[:12])
    i = 12
    if not flags & 0x8000:  # a query, not a reply
        return
    for _ in range(qd):
        i = read_name(d, i)[1] + 4
    for _ in range(an + ns + ar):
        name, i = read_name(d, i)
        rtype, _, _, n = struct.unpack('>2HIH', d[i:i + 10])
        i += 10
        if rtype == 1 and n == 4:
            yield name, socket.inet_ntoa(d[i:i + 4])
        i += n


def query(name):
    q = b''.join(bytes([len(p)]) + p.encode() for p in name.split('.'))
    return struct.pack('>6H', 0, 0, 1, 0, 0, 0) + q + b'\0' + struct.pack('>2H', 1, 1)


own = [ip for ip in sys.argv[1].split() if ':' not in ip] or ['0.0.0.0']
want = {f'herover-{i}.local': i for i in sys.argv[2:]}

senders = []
for ip in own:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(ip))
    senders.append(s)
socks = list(senders)
try:  # multicast replies; bound to the group only, so avahi loses no packets
    m = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    m.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    m.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    m.bind((GROUP, PORT))
    for ip in own:
        m.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                     socket.inet_aton(GROUP) + socket.inet_aton(ip))
    socks.append(m)
except OSError:
    pass

end = time.monotonic() + WAIT_S
next_query = 0.0
while want and time.monotonic() < end:
    if time.monotonic() >= next_query:
        next_query = time.monotonic() + RETRY_S
        for s in senders:
            for name in want:
                try:
                    s.sendto(query(name), (GROUP, PORT))
                except OSError:
                    pass  # this interface has no route
    for s in select.select(socks, [], [], 0.1)[0]:
        try:
            for name, ip in a_records(s.recv(9000)):
                if name in want:
                    print(want.pop(name), ip)
        except (OSError, ValueError, IndexError, struct.error):
            pass
PY
}
# shellcheck disable=SC2046
lookup "$(hostname -I 2>/dev/null || true)" $(awk '{print $1}' <<< "$robots") > "$tmp/ips"

map='' missing=0
while read -r id host; do
  ip=$(awk -v id="$id" '$1 == id {print $2; exit}' "$tmp/ips")
  if [ -z "$ip" ]; then
    echo "herover-$id  not found, left at $host"
    missing=$((missing + 1))
    continue
  fi
  if ! command -v ping > /dev/null; then alive='not pinged'
  elif ping -c 1 -W 2 "$ip" > /dev/null 2>&1; then alive='answers ping'
  else alive='NO PING REPLY'; fi
  if [ "$ip" = "$host" ]; then was='unchanged'; else was="was $host"; fi
  echo "herover-$id  $ip  ($alive, $was)"
  map="$map $id=$ip"
done <<< "$robots"

if [ -z "$map" ]; then
  echo "no robot found. Check that the robots are on, the laptop is on their WiFi" >&2
  echo "(own addresses: $(hostname -I 2>/dev/null || echo unknown)) and, in Docker, --network host is used." >&2
  exit 1
fi

# Replace only the host value of the robots found; comments stay.
awk -v map="$map" '
  BEGIN { n = split(map, pair, " "); for (i = 1; i <= n; i++) { split(pair[i], kv, "="); ip[kv[1]] = kv[2] } }
  /^[[:space:]]*#/ { print; next }
  /^[[:space:]]*-/ { id = "" }
  /^[[:space:]]*(-[[:space:]]+)?id:[[:space:]]*[0-9]+/ {
    match($0, /[0-9]+/); id = substr($0, RSTART, RLENGTH)
  }
  id != "" && /^[[:space:]]*(-[[:space:]]+)?host:/ {
    if (id in ip) {
      match($0, /host:[[:space:]]*/)
      head = substr($0, 1, RSTART + 4); rest = substr($0, RSTART + RLENGTH)
      sub(/^[^[:space:]#]+/, "", rest)
      if (rest ~ /^#/) rest = " " rest
      $0 = head " " ip[id] rest
    }
    id = ""
  }
  { print }' "$tmp/old" > "$tmp/new"

if cmp -s "$tmp/old" "$tmp/new"; then
  echo "$file is already up to date"
elif [ "$dry_run" = 1 ]; then
  echo "dry run, $file not changed:"
  diff "$tmp/old" "$tmp/new" || true
else
  cat "$tmp/new" > "$file"   # in place: keeps owner, mode and symlinks
  echo "updated $file; restart cmd_vel_bridge to use it"
fi
[ "$missing" = 0 ]   # exit 1 if some robots were not found
