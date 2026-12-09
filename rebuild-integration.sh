#!/bin/bash
# Rebuild nfar/integration = origin/master + a merge of every ref listed in
# topics.txt, as committed on the local nfar/recipe branch. Run it from the
# nfar/integration worktree. Conflicts already resolved once are replayed by git
# rerere; a new one stops the script: resolve it, `git commit --no-edit`, then
# run it again.
# The branch only moves forward: each rebuild is committed on top of the previous
# nfar/integration, with the rebuilt tree, so a pull never needs a force.
set -euo pipefail

git config rerere.enabled true
git config rerere.autoupdate true

# The local nfar/recipe branch: keep it in step with the fork's.
topics=$(git show refs/heads/nfar/recipe:topics.txt \
  | sed 's/#.*//' | awk 'NF {print $1}')

git fetch -q origin
git fetch -q nfar
for ref in $topics; do
  case $ref in
    upstream-pr/*) git fetch -q origin "+pull/${ref#upstream-pr/}/head:refs/remotes/$ref" ;;
    nfar/*) git rev-parse -q --verify "refs/remotes/nfar/$ref" >/dev/null \
      || { echo "missing on the fork: $ref" >&2; exit 1; } ;;
  esac
done

prev=$(git rev-parse -q --verify refs/remotes/nfar/nfar/integration || true)
git switch -q --detach origin/master
for ref in $topics; do
  case $ref in nfar/*) rev="nfar/$ref" ;; *) rev="$ref" ;; esac
  echo "== $ref"
  if ! git merge -q --no-ff --no-edit -m "Merge $ref into nfar/integration" "$rev"; then
    if [ -z "$(git ls-files -u)" ]; then
      git commit -q --no-edit  # rerere resolved every conflict
    else
      echo "new conflict merging $ref: resolve it, git commit --no-edit, rerun" >&2
      exit 1
    fi
  fi
done

built=$(git rev-parse HEAD)
if [ -n "$prev" ] && git diff --quiet "$prev" "$built"; then
  git switch -q -C nfar/integration "$prev"
  echo "no change since $(git rev-parse --short "$prev"): nothing to push"
  exit 0
fi
if [ -n "$prev" ]; then
  # Parents: the previous integration (fast-forward), then the rebuild (its merges).
  built=$(git commit-tree "$built^{tree}" -p "$prev" -p "$built" \
    -m "Rebuild nfar/integration from nfar/recipe $(git rev-parse --short refs/heads/nfar/recipe)")
fi
git switch -q -C nfar/integration "$built"

# One dated tag per rebuild: nfar/int-<date>, then -2, -3 the same day.
tag="nfar/int-$(date +%F)"
n=2
while git rev-parse -q --verify "refs/tags/$tag" >/dev/null \
  || git ls-remote --exit-code --tags nfar "refs/tags/$tag" >/dev/null; do
  tag="nfar/int-$(date +%F)-$n"
  n=$((n + 1))
done
git tag "$tag"
echo "built $tag; push with: git push nfar nfar/integration $tag"
