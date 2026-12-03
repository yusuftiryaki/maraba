#!/usr/bin/env bash
# The fleet agent end to end against a REAL local orchadOS: the simulated robot
# takes an order from orchadOS's ops, mows the fixture parcel and reports back
# (ros2/src/robot_sim/test/test_fleet_e2e.py; docs/missions.md, "Uçtan uca:
# gerçek orchadOS'a karşı"). Manual only, ~5 h (three ~1.5-2 h runs).
#
#   # in orchadOS:  pnpm db:start && pnpm db:reset
#   #               pnpm exec supabase status -o env    (API_URL, ANON_KEY, SERVICE_ROLE_KEY)
#   ORCHADOS_E2E_URL=http://127.0.0.1:54321 \
#   ORCHADOS_E2E_ANON_KEY=... ORCHADOS_E2E_SERVICE_KEY=... \
#     ./scripts/fleet_e2e.sh [pytest args, e.g. -k restart]
#
# From the dev container: --network=host on Linux, so 127.0.0.1:54321 is the
# host's Supabase; with Docker Desktop (macOS, Windows) it is
# http://host.docker.internal:54321. The service key is for the local stack
# only (testing.seed_robot_sim); never point this at a hosted project.

set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

missing=()
for name in ORCHADOS_E2E_URL ORCHADOS_E2E_ANON_KEY ORCHADOS_E2E_SERVICE_KEY; do
  [[ -n "${!name:-}" ]] || missing+=("${name}")
done
if [[ ${#missing[@]} -gt 0 ]]; then
  echo "!! not set: ${missing[*]}" >&2
  sed -n '2,16p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
  exit 2
fi

url="${ORCHADOS_E2E_URL%/}"
case "${url}" in
  http://127.0.0.1:*|http://localhost:*|http://host.docker.internal:*) ;;
  *) echo "!! ${url} is not a local orchadOS; this run seeds and dispatches with the service key" >&2
     exit 2 ;;
esac

echo ">> orchadOS at ${url}"
if ! curl -fsS -o /dev/null -H "apikey: ${ORCHADOS_E2E_ANON_KEY}" "${url}/rest/v1/"; then
  echo "!! no PostgREST at ${url}/rest/v1/: in orchadOS, pnpm db:start && pnpm db:reset" >&2
  exit 1
fi
# The live channel needs Realtime (orchadOS supabase/config.toml [realtime]).
if ! curl -fsS -o /dev/null "${url}/realtime/v1/api/ping"; then
  echo "!! no Realtime at ${url}/realtime/v1/: is it enabled in supabase/config.toml?" >&2
  exit 1
fi

# The transport's live test (in the fleet stage) reads its own names.
export ORCHADOS_TEST_SUPABASE_URL="${ORCHADOS_TEST_SUPABASE_URL:-${url}}"
export ORCHADOS_TEST_SUPABASE_ANON_KEY="${ORCHADOS_TEST_SUPABASE_ANON_KEY:-${ORCHADOS_E2E_ANON_KEY}}"
FLEET_PYTEST_ARGS="$*" exec "${REPO}/scripts/ci.sh" fleet
