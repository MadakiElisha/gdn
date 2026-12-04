#!/bin/bash
# The self-hosted GitHub Actions runner for the simulation check (roadmap R2.9a): this
# machine flies the smoke tier on every same-repository pull request
# (.github/workflows/sim.yml, tools/sim_smoke.py).
#
#   tools/ci_runner.sh install TOKEN   # download, check and register the runner; start it as a user service
#   tools/ci_runner.sh status          # is it running, and its last lines
#   tools/ci_runner.sh stop | start    # e.g. stop it before a long batch of your own
#   tools/ci_runner.sh remove TOKEN    # unregister it and delete the service (TOKEN: a removal token)
#
# TOKEN: GitHub, the repository's Settings > Actions > Runners > New self-hosted runner,
# Linux x64: the token in its "./config.sh --url ... --token XXXX" line (valid for an hour).
# For remove, the same page's runner > Remove gives a removal token.
#
# It goes into ~/actions-runner (RUNNER_DIR to change), registers with the labels
# self-hosted, linux, x64 and gdn-sim (the workflow asks for gdn-sim), and runs as this
# user under systemd --user, so it needs no sudo and runs with this user's docker access.
# "loginctl enable-linger" keeps it running when you're logged out (it asks for sudo once).
#
# Only same-repository PRs run on it (the workflow's job condition); a fork's PR never
# does. Also set, on GitHub: Settings > Actions > General > "Require approval for all
# external contributors". Anyone who can push a branch to the repository can run code on
# this machine through a PR: that's the trade-off of a self-hosted runner.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION=2.338.2     # actions/runner release (2026-10-26); the runner updates itself after that
SHA256=baebf204307bac6193480852732f0aba2ae97b6c5597c244f4d5558390147c40   # its linux-x64 tarball
RUNNER_DIR="${RUNNER_DIR:-$HOME/actions-runner}"
REPO_URL="$(git -C "$ROOT" remote get-url origin | sed -E 's#^git@github.com:#https://github.com/#; s#\.git$##')"
UNIT=gdn-actions-runner.service
UNIT_FILE="$HOME/.config/systemd/user/$UNIT"
die() { echo "ci_runner: $*" >&2; exit 1; }

install() {
  local token="${1:-}"
  [ -n "$token" ] || die "give the registration token (see the top of this file)"
  command -v docker >/dev/null || die "no docker"
  docker info >/dev/null 2>&1 || die "this user can't use docker (add it to the docker group)"
  command -v nvidia-ctk >/dev/null || echo "ci_runner: warning, no nvidia-ctk: the flights need the GPU in docker" >&2
  mkdir -p "$RUNNER_DIR"
  cd "$RUNNER_DIR"
  if [ ! -x ./config.sh ]; then
    local tgz="actions-runner-linux-x64-$VERSION.tar.gz"
    curl -fsSL -o "$tgz" "https://github.com/actions/runner/releases/download/v$VERSION/$tgz"
    echo "$SHA256  $tgz" | sha256sum -c - || die "checksum mismatch on $tgz"
    tar xzf "$tgz" && rm -f "$tgz"
  fi
  ./config.sh --unattended --url "$REPO_URL" --token "$token" --name "$(hostname)-gdn-sim" \
    --labels gdn-sim --work _work --replace
  # The workflow seeds the runner's checkout with the simulation's worlds and maps from here.
  grep -q '^GDN_DATA_SEED=' .env 2>/dev/null || echo "GDN_DATA_SEED=$ROOT/data" >> .env
  mkdir -p "$(dirname "$UNIT_FILE")"
  cat > "$UNIT_FILE" <<EOF
[Unit]
Description=GitHub Actions runner for GDN's simulation check (tools/ci_runner.sh)
After=network-online.target docker.service

[Service]
WorkingDirectory=$RUNNER_DIR
ExecStart=$RUNNER_DIR/run.sh
Restart=on-failure
RestartSec=30
KillSignal=SIGINT
TimeoutStopSec=60

[Install]
WantedBy=default.target
EOF
  systemctl --user daemon-reload
  systemctl --user enable --now "$UNIT"
  echo "ci_runner: registered with $REPO_URL as $(hostname)-gdn-sim (labels self-hosted, linux, x64, gdn-sim)"
  loginctl show-user "$USER" -p Linger 2>/dev/null | grep -q yes ||
    echo "ci_runner: to keep it running while you're logged out: sudo loginctl enable-linger $USER"
}

case "${1:-}" in
  install) install "${2:-}" ;;
  start) systemctl --user start "$UNIT" ;;
  stop) systemctl --user stop "$UNIT" ;;
  status) systemctl --user --no-pager status "$UNIT" || true ;;
  remove)
    [ -n "${2:-}" ] || die "give a removal token"
    systemctl --user disable --now "$UNIT" 2>/dev/null || true
    rm -f "$UNIT_FILE"; systemctl --user daemon-reload
    (cd "$RUNNER_DIR" && ./config.sh remove --token "$2")
    echo "ci_runner: removed (the files stay in $RUNNER_DIR)" ;;
  *) sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
