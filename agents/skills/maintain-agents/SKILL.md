---
name: maintain-agents
description: Review the whole repository and update the root AGENTS.md. Use when asked to refresh project instructions, check for stale agent guidance, or sync AGENTS.md with changes to architecture, tooling, or workflows.
---

# Maintain AGENTS.md

Help the next contributor understand what the project does, where to make a change,
and how to verify it. Edit only the root `AGENTS.md`.

## Read the repository

1. Read `AGENTS.md` in full. Check `git status --short` and the staged and unstaged
   diffs for that file so you can preserve existing work.
2. Inventory the repository with `git ls-files --cached --others --exclude-standard`.
   Read all project-authored text files in batches, including hidden configuration,
   CI workflows, documentation, skills, source, tests, examples, and experiments.
   Track coverage by directory. Skip secrets, generated output, logs, caches, vendored
   dependencies, and binaries. Read symlink targets inside the repository only once.
3. Trace the public API through the backend contracts to both implementations.
   Compare examples with tests and implementation. Check development commands against
   the Makefile, package configuration, hooks, and CI. Do not run flight scripts.

## Update the guidance

- Start with a short description of the SDK, its users, and the main module boundaries.
  Include paths when they help someone find the right place to make a change.
- Correct stale facts and add durable, actionable guidance about setup, testing, and
  project conventions. Distinguish implemented features from stubs and experiments.
- Preserve explicit team rules, including docstrings, local cleanup, and commits.
  An inconsistent implementation is not evidence that a rule was revoked.
- Prefer a focused edit over a rewrite. Omit file inventories, temporary workarounds,
  machine-specific details, and speculative plans. If sources conflict and you cannot
  resolve the discrepancy, report it rather than inventing a rule.

## Verify and finish

Check every changed path, command, and API name against the repository. Review the diff
and run `git diff --check -- AGENTS.md`. Follow the repository's commit policy, staging
only your edits. If the guidance is already accurate, make no edit or empty commit.
Summarize what changed, the evidence for it, and any gaps in coverage.
