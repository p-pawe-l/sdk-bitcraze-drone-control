---
name: maintain-readme
description: Review the whole repository and refresh the root README.md. Use when asked to maintain the README, check download and build instructions, or sync the project introduction with the SDK.
---

# Maintain README.md

Write for someone downloading the SDK for the first time. Edit only the root `README.md`.

## Review the repository

1. Read `AGENTS.md` and `README.md`. Check `git status --short` and staged and unstaged
   README changes to preserve existing work.
2. Use `git ls-files --cached --others --exclude-standard` to inventory the repository.
   Read the project-authored text files in batches, tracking coverage by directory.
   Include hidden configuration, CI, docs, skills, source, tests, examples, and experiments.
   Skip secrets, generated files, logs, caches, vendored dependencies, and binaries.
   Read in-repository symlink targets only once.
3. Check the public API and examples for the project's purpose. Verify the canonical
   clone URL against the repository remote, omitting credentials and local paths.
   Confirm prerequisites, commands, and build outputs against package metadata, the
   lockfile, build configuration, and CI. Distinguish shared setup from local experiments.

## Keep the README short

- Start with the project name and one or two sentences about what users can do.
  Preserve an existing header photo. Add one only when the user chooses an image;
  include descriptive alt text and verify its path.
- Give the prerequisites and one copyable sequence from cloning the repository through
  building it. Say where to find the resulting artifacts.
- Keep architecture notes, contributor policies, tutorials, and roadmaps out of this
  quick introduction. Make the smallest edits needed to correct stale information.

## Check and commit

Verify setup and build commands in a clean temporary checkout when possible. Check the
expected artifacts and report any unverified steps. Avoid running flight scripts.
Review the diff, run `git diff --check -- README.md`, and follow the repository's commit
policy for your edits only. If the README is current, leave it unchanged.
