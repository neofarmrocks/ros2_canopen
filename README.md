# nfar/recipe

How `nfar/integration`, the ros2_canopen that Neofarm runs, is built.

- `topics.txt` lists the branches merged on top of upstream `origin/master`: our upstream PRs and
  other people's open upstream PRs we need now.
- `rebuild-integration.sh` rebuilds `nfar/integration` from that list and tags the result
  `nfar/int-<date>` (`-2`, `-3` for a second rebuild the same day).

Rules:

- Never commit on `nfar/integration`. Fix the topic branch, push it, rebuild.
- `nfar/integration` only moves forward: each rebuild is a commit on top of the previous one, whose
  second parent is the fresh rebuild. Never force-push it; `git pull` and `vcs pull` keep working.
- `ros2.repos` follows the branch. The dated tags tell which version ran when; a build records
  the sha it used.
- Push `nfar/integration` only after its build and tests pass: every consumer picks it up.
- Once upstream merges a topic, remove its line. If it merged a different version of a change we
  carry, drop ours.
- Conflict resolutions are remembered by `git rerere` in the local `.git/rr-cache`, so rebuild
  from the same clone, or replay them elsewhere with git's `contrib/rerere-train.sh`.

Remotes expected: `origin` = ros-industrial/ros2_canopen, `nfar` = neofarmrocks/ros2_canopen.
