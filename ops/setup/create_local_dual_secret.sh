#!/usr/bin/env bash
# Create the loopback telemetry signing key without replacing an existing key.
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
SECRET="$REPO_ROOT/config/local_dual/hand.secret"

[[ "$(git -C "$REPO_ROOT" branch --show-current)" == fr3_sharpa ]] || {
  echo "Local dual secrets may only be created on branch fr3_sharpa." >&2
  exit 2
}
mkdir -p -- "$(dirname -- "$SECRET")"

if [[ -e "$SECRET" || -L "$SECRET" ]]; then
  if [[ -L "$SECRET" || ! -f "$SECRET" || \
        "$(stat -c '%u' -- "$SECRET")" != "$(id -u)" ]]; then
    echo "Existing hand.secret is not a regular file owned by this user." >&2
    exit 2
  fi
  mode="$(stat -c '%a' -- "$SECRET")"
  if (( (8#$mode & 077) != 0 )); then
    echo "Existing hand.secret permissions are too broad; set them to 600 manually." >&2
    exit 2
  fi
  if (( $(stat -c '%s' -- "$SECRET") < 32 )); then
    echo "Existing hand.secret is too short; refusing to replace it." >&2
    exit 2
  fi
  echo "Existing private hand.secret is present and permissions are safe."
  exit 0
fi

umask 077
temporary="$(mktemp "$REPO_ROOT/config/local_dual/.hand.secret.XXXXXX")"
trap 'rm -f -- "$temporary"' EXIT
python3 -c 'import secrets; print(secrets.token_hex(32))' > "$temporary"
chmod 600 "$temporary"
if ! ln -- "$temporary" "$SECRET" 2>/dev/null; then
  echo "hand.secret appeared while the new key was being created; nothing was overwritten." >&2
  exit 2
fi
rm -f -- "$temporary"
trap - EXIT
echo "Created $SECRET with mode 600. The key is local-only and must not be committed."
