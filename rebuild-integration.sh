#!/bin/bash
# Rebuild nfar/integration = origin/master + a merge of every ref listed in
# topics.txt, as committed on the local nfar/recipe branch. Run it from the nfar/integration
# worktree. Conflicts already resolved once are replayed by git rerere; a new
# one stops the script: resolve it, `git commit --no-edit`, then run it again.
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

git switch -q -C nfar/integration origin/master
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

tag="nfar/int-$(date +%F)-$(git rev-parse --short HEAD)"
git tag "$tag"
echo "built $tag; push with: git push -f nfar nfar/integration && git push nfar $tag"
