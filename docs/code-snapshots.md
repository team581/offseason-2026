# Code snapshots

Every deploy and sim launch of comp-bot saves a hidden git snapshot of the exact code it used,
including uncommitted changes and new files. The robot log records which snapshot it ran.
Your files, staged changes, and current branch aren't touched.

If git can't save a snapshot, the deploy continues, prints a warning, and logs an empty ID.

## Find the code for a log

Open the log and copy `Metadata/CodeSnapshot/ID`, ex. `20261227-130501-1a2b3c4d`. Then:

```sh
# What was uncommitted in that run
git show refs/code-snapshots/<ID>

# What changed between two runs
git diff refs/code-snapshots/<ID 1> refs/code-snapshots/<ID 2>

# Bring one file back
git restore --source=refs/code-snapshots/<ID> -- path/to/File.java

# List every snapshot
git for-each-ref refs/code-snapshots
```

Snapshots only exist on the computer that made them. They aren't pushed with your branches.
