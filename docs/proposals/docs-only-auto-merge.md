# Proposal: docs-only auto-merge

Status: proposed, not active. Nothing here applies to PRs until a maintainer adopts it and the
[contributor requirements](../CONTRIBUTING.md) say so.

Adoption starts with a dry run that reports which PRs qualify and why.

- Limit eligibility to ready PRs from this repository into `bp-dev`, submitted by an explicitly approved
  GitHub account or App. A maintainer or trusted App can nominate a PR with `automerge:docs`. Verify the
  author and changed paths independently of titles, branch names, and labels.
- Allow only explicitly listed, low-risk documentation paths. Keep the contributor requirements, agent
  instructions (`AGENTS.md` and its links), safety and release policy, CI, dependency pins, and driving code on the
  manual review path.
- Require all branch protection checks to pass for the current candidate and honor branch protection and
  required reviews. A scoped App would recheck eligibility against the latest base and head immediately
  before squash-merging with a matching head SHA.
