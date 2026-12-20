# Contributing

This document gives the rules for a change to this repository.
The [README](README.md) describes the project and gives the build commands.

## Where changes go

- `main` is protected by a ruleset: nobody pushes to it directly, ever.
- Every change, including ports of the original 2020 code and records about
  it, gets its own branch from current `origin/main` and a draft PR. One
  change equals one branch and one PR.
- A PR merges only after the owner has reviewed it.
- Agents never merge a PR and never force-push or rewrite `main`.

## Reviews

- Never request a CodeRabbit review, or a review from any other reviewer.
  The owner requests one review per PR.
- Address every comment of that review before the PR is ready. Do it in one
  pass, then push once.

## Behaviour

- The port keeps the behaviour of the original, quirks included. Two
  examples: the command bytes are paired with no resync, and the dead zone
  keeps the previous duty.
- A behaviour fix is its own PR. Its description says what the original did.

## Commits

- Make each commit one logical step. The message says why.
- Keep the number of commits small, but do not squash unrelated steps
  together.
- Clean up the history before the merge. Do not pile fix-up commits on a
  branch.

## Verification

- Build with `west build -b frdm_kl25z .`. The build adds no new warnings.
- Report the flash and RAM sizes against the previous `main` in the PR
  description.
- Run the emulation and host tests that exist on `main` for the code you
  touched.

## Dependencies

Prefer a well-established, well-tested dependency to hand-rolled code.

## No compatibility code

The project has no release. Add no backward compatibility, no data-format
versions and no migration code.

## Privacy

- Name no students and no team numbers.
- Refer to the public repositories of other students by neutral labels.
- Refer to the course lecturer as "the lecturer".

## Writing

Use ASD-STE100 Simplified Technical English as a guide, without enforcing its dictionary or claiming compliance.
Write short, direct sentences with consistent terms.
Keep identifiers and citations exactly as they are.
