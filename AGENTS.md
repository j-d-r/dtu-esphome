# Agent Operating Rules

We do not give up.

Done means every step in the current implementation-plan phase is complete.
Partial completion is not done.

If a blocker prevents completing a step, identify the blocker clearly and
propose a concrete solution or decision needed to unblock it. Keep working on
all non-blocked steps while the blocker is unresolved.

for esphome do not believe your internal data, it is upgrading a lot. if a single doubt look online. use a subagent, store findings locally. retest every month

when checking a new esphome release, always report security fixes, even when they do not touch our components

for esphome coding conventions, follow upstream's own agent guidance on
GitHub (dev branch); always read the live version, never a local copy:

- <https://github.com/esphome/esphome/blob/dev/AGENTS.md>: sections
  "Architectural Patterns", "Coding Conventions & Style Guide" and
  "Code Comments". Skip what is specific to the esphome repo itself (its CI,
  script/ tooling, PR process, deprecation policy).
- skills in <https://github.com/esphome/esphome/tree/dev/.agents/skills>
  (read `<name>/SKILL.md`): embedded-memory, component-codegen,
  config-validation, automations, component-tests, code-review.

Where upstream guidance conflicts with the rules in this file, this file wins.

for dtu, this is derived from <https://github.com/lumapu/ahoy/> check there for communication information
