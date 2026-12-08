# nfar/recipe

How `nfar/integration`, the ros2_canopen that Neofarm runs, is built.

- `topics.txt` lists the branches merged on top of upstream `origin/master`: our upstream PRs and
  other people's open upstream PRs we need now.
- `rebuild-integration.sh` recreates `nfar/integration` from that list and tags the result
  `nfar/int-<date>-<sha>`.

Rules:

- Never commit on `nfar/integration`. Fix the topic branch, push it, rebuild.
- `ros2.repos` pins a `nfar/int-*` tag (or its sha), never the branch: the branch is force-pushed
  at every rebuild, the tags keep every deployed version reachable.
- Once upstream merges a topic, remove its line. If it merged a different version of a change we
  carry, drop ours.
- Conflict resolutions are remembered by `git rerere` in the local `.git/rr-cache`, so rebuild
  from the same clone, or replay them elsewhere with git's `contrib/rerere-train.sh`.

Remotes expected: `origin` = ros-industrial/ros2_canopen, `nfar` = neofarmrocks/ros2_canopen.
