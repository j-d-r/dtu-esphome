---
name: opendtu-upstream-check
description: >-
  Check what changed in OpenDTU and whether it matters to this repo. Compares
  OpenDTU's supported inverters and serial prefixes with ours, and goes through
  its bug fixes to see whether the same bug exists in our code. Use this skill
  whenever the user mentions OpenDTU changes, releases or fixes, asks if we are
  missing an inverter, model or serial prefix, reports a serial that is rejected
  as unsupported, or wants a periodic review of the upstream Hoymiles projects,
  even if they only ask "anything new in OpenDTU?".
---

# OpenDTU upstream check

OpenDTU (<https://github.com/tbnobody/OpenDTU>) is this repo's source for the
HMS and HERF families and one of its two radio references. It meets new
inverters and protocol bugs first, so a review has two questions: do they
support an inverter we reject, and did they fix a bug we also have?

Findings go in `components/hoymiles_dtu_base/REFERENCE_NOTES.md` ("the notes").

## 1. Set the range

```sh
grep -n '^## OpenDTU' components/hoymiles_dtu_base/REFERENCE_NOTES.md
git clone --filter=blob:none https://github.com/tbnobody/OpenDTU.git <temp dir>/OpenDTU
```

The latest OpenDTU heading in the notes names the last version and commit
reviewed. Call that commit `OLD`. Clone outside this repo, and review up to
`master`, not only the latest release, because fixes land there first.

If the user names a range, use that instead. Where it overlaps an earlier
review, check those verdicts against today's code rather than repeating them.

If `OLD..master` is empty, say so and still do step 2: our own table may have
changed. Then skip to step 4.

## 2. Compare inverters and prefixes

```sh
uv run python .agents/skills/opendtu-upstream-check/scripts/compare_inverters.py \
  <temp dir>/OpenDTU --since OLD
```

The script runs OpenDTU's real serial rules on every possible prefix, since the
HM rule is a bitmask that is easy to misread. It compares prefix, model numbers,
channel count and radio. Exit status 0 means nothing to look at. 1 means it
listed something, either a difference from our table or a change OpenDTU made
since `OLD`; the second kind may already be handled here. 2 means it could not
compare. On 2, OpenDTU's code has probably
changed shape: read the files it names and fix the script, rather than reporting
that nothing changed.

It cannot see record layouts. If a file under `lib/Hoymiles/src/inverters/`
changed, compare its `byteAssignment[]` with the matching `*_LAYOUT` in
`protocol.cpp`. This matters even when the prefixes agree, because a wrong
layout decodes to plausible but wrong values.

Two differences are deliberate and listed separately by the script: HMT
(three-phase) is out of scope, and we list HM prefixes one by one where OpenDTU
accepts a wide range. Mention them only if they changed.

## 3. Go through the fixes

```sh
git -C <temp dir>/OpenDTU log --reverse --format='%h %cs %s' OLD..origin/master
git -C <temp dir>/OpenDTU log --reverse -p OLD..origin/master -- lib/Hoymiles lib/CMT2300a
```

Read every commit that touches those two libraries. Commit subjects are not
enough: fixes hide under "refactor" or "cleanup", and some are reverted later in
the same range. Outside them, use the subjects to pick out anything about
polling, time sync, limits or inverter data in `src/`. Skip the web app, MQTT,
display and network code, which has no counterpart here.

| OpenDTU | Here (`components/`) |
| --- | --- |
| `inverters/*`, `parser/StatisticsParser` | `hoymiles_dtu_base/protocol.cpp`, `__init__.py` |
| `commands/*`, `crc.*` | `hoymiles_dtu_base/protocol.cpp`, `inverter.cpp` |
| `HoymilesRadio.cpp`, `Hoymiles.cpp` | `hoymiles_dtu_base/dtu_base.cpp` |
| `HoymilesRadio_NRF.*` | `hoymiles_dtu_rf24/` |
| `HoymilesRadio_CMT.*`, `lib/CMT2300a/*` | `hoymiles_dtu_cmt/` |

For each fix, work out what went wrong and what triggers it, then look for that
trigger in our code. This repo is a separate implementation, so different names
or structure prove nothing either way. Give each one a verdict:

- **Applies**: the same input or timing goes wrong here. Point to our line and
  describe the failure. Where practical, prove it with a failing test in
  `tests/native/` or `tests/unit/`.
- **Does not apply**: name what protects us, such as a length check or a feature
  we do not have. "Our code is different" is not a reason.
- **Unclear**: say what would settle it. This is often a hardware test, since
  radio timing cannot be proved by reading code.

Where OpenDTU and Ahoy disagree on HM radio behaviour, Ahoy is this repo's
reference. Record the disagreement instead of treating it as a bug.

## 4. Record and report

Add a section to the notes, even when nothing applies, so that the next review
starts from the right commit. Notes are not a fix, so "just the verdicts" or
"don't fix anything" still means recording them. Skip it only if the user asks
for no file changes at all.

```markdown
## OpenDTU <old> -> <new> (`<commit>`) review, <YYYY-MM-DD>
```

Give the inverter result, then each relevant fix with its commit and verdict. If
there were no new commits, add the date to the existing section instead.

Tell the user: what applies to us and how serious it is, missing inverters or
prefixes, anything unclear, then the range reviewed. Group the fixes that do not
apply into a line or two.

This is a check, so propose code changes and let the user decide, unless they
asked for fixes too. When they do:

- A new prefix or model goes in `FAMILIES` in `hoymiles_dtu_base/__init__.py`,
  `tests/unit/test_families.py`, the README's supported models, and the notes.
  Search `docs/` for the family too. Confirm the record layout first.
- Say that it is not hardware-verified unless it was tested on a real inverter.
- OpenDTU is GPL-2.0-or-later, so its code may be reused if `NOTICE` records the
  source path and commit. Ahoy code must not be copied.
