"""Compare OpenDTU's inverter list and serial prefixes with this repo's.

    uv run python .agents/skills/opendtu-upstream-check/scripts/compare_inverters.py \
        OPENDTU_CHECKOUT [--ref REF] [--since OLD_REF]

Runs OpenDTU's own isValidSerial() rules, in addInverter() order, on all 65536
prefixes. The rules are translated from C++, never executed as C++; one that the
translation does not understand is an error, not a silent skip.

Exit status: 0 nothing to look at, 1 differences here or changes
in OpenDTU since OLD_REF, 2 could not compare.
"""

import argparse
import ast
from collections import defaultdict
from pathlib import Path
import re
import subprocess
import sys

REPO = Path(__file__).resolve().parents[4]
LIB = "lib/Hoymiles/src"
# Three-phase, left out on purpose: see REFERENCE_NOTES.md, "Project scope".
OUT_OF_SCOPE = "HMT"
# MI 3rd generation (serials 10xx) speaks the HM protocol and is listed as HM here.
SAME_AS = {"MI": "HM"}
CASTS = {f"uint{n}_t": (lambda v, m=(1 << n) - 1: int(v) & m) for n in (8, 16, 32, 64)}
ALLOWED = (
    ast.Module, ast.If, ast.Return, ast.Assign, ast.Expr, ast.Name, ast.Load,
    ast.Store, ast.Constant, ast.List, ast.Subscript, ast.BoolOp, ast.And, ast.Or,
    ast.UnaryOp, ast.Not, ast.Invert, ast.BinOp, ast.BitAnd, ast.BitOr, ast.BitXor,
    ast.LShift, ast.RShift, ast.Add, ast.Sub, ast.Compare, ast.Eq, ast.NotEq, ast.Lt,
    ast.LtE, ast.Gt, ast.GtE, ast.Call, ast.FunctionDef, ast.arguments, ast.arg,
)  # fmt: skip


class CompareError(Exception):
    """The two lists cannot be compared."""


def git(checkout, *args):
    run = subprocess.run(
        ["git", "-C", str(checkout), *args],
        capture_output=True,
        text=True,
        check=False,
    )
    if run.returncode:
        raise CompareError(f"git {' '.join(args)}: {run.stderr.strip()}")
    return run.stdout


def function_body(source, signature):
    """Text between the braces of the first function matching signature."""
    match = re.search(signature + r"[^{;]*\{", source)
    if not match:
        raise CompareError(f"no function matches {signature}")
    depth, start = 1, match.end()
    for pos in range(start, len(source)):
        depth += {"{": 1, "}": -1}.get(source[pos], 0)
        if not depth:
            return source[start:pos]
    raise CompareError(f"unbalanced braces after {signature}")


def translate(body, name):
    """Python function for the small C++ subset isValidSerial() is written in."""
    body = re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.DOTALL)
    body = re.sub(r"static_cast<(\w+)>", r"\1", body)
    body = body.replace("&&", " and ").replace("||", " or ")
    body = re.sub(r"!(?!=)", " not ", body)
    body = re.sub(r"\btrue\b", "True", body)
    body = re.sub(r"\bfalse\b", "False", body)
    lines, indent = ["def rule(serial):"], 1
    for text, end in re.findall(r"([^;{}]*)([;{}])", body):
        stmt = " ".join(text.split())
        if end == "}":
            if stmt:
                raise CompareError(f"{name}: cannot translate '{stmt}'")
            indent -= 1
            continue
        if array := re.fullmatch(r"(?:const )?uint\d+_t (\w+)\[(\d+)\]", stmt):
            stmt = f"{array[1]} = [{', '.join('0' * int(array[2]))}]"
        elif decl := re.fullmatch(r"(?:const )?(uint\d+_t) (\w+) = (.+)", stmt):
            stmt = f"{decl[2]} = {decl[1]}({decl[3]})"
        elif end == "{":
            stmt = re.sub(r"^else if\b", "elif", stmt) + ":"
        if stmt:
            lines.append("    " * indent + stmt)
        indent += end == "{"
    source = "\n".join(lines)
    try:
        tree = ast.parse(source)
    except SyntaxError as err:
        raise CompareError(f"{name}: cannot translate\n{source}") from err
    for node in ast.walk(tree):
        known_call = not isinstance(node, ast.Call) or (
            isinstance(node.func, ast.Name) and node.func.id in CASTS
        )
        if not isinstance(node, ALLOWED) or not known_call:
            raise CompareError(f"{name}: unexpected {type(node).__name__}\n{source}")
    scope = {"__builtins__": {}, **CASTS}
    exec(compile(tree, name, "exec"), scope)  # noqa: S102 - checked against ALLOWED
    return scope["rule"]


def opendtu_inverters(checkout, ref):
    """Prefix -> class name, class name -> (hub, type name), and the devInfo models."""

    def show(path):
        return git(checkout, "show", f"{ref}:{LIB}/{path}")

    add = function_body(show("Hoymiles.cpp"), r"HoymilesClass::addInverter\(")
    order = re.findall(r"(\w+)::isValidSerial", add)
    radios = dict(re.findall(r"make_shared<(\w+)>\((_radio\w+)", add))
    on_disk = {
        Path(path).stem
        for path in git(
            checkout, "ls-tree", "--name-only", ref, f"{LIB}/inverters/"
        ).splitlines()
        if path.endswith(".cpp") and "Abstract" not in path
    }
    if set(order) != on_disk or set(order) != set(radios):
        raise CompareError(
            f"addInverter() uses {sorted(order)}, but inverters/ has {sorted(on_disk)}"
        )
    rules, classes = [], {}
    for name in order:
        source = show(f"inverters/{name}.cpp")
        body = function_body(source, rf"bool {name}::isValidSerial\(")
        rules.append((name, translate(body, name)))
        label = re.search(r'return "([^"]+)"', function_body(source, r"::typeName\("))
        hubs = {"_radioCmt": "hoymiles_dtu_cmt", "_radioNrf": "hoymiles_dtu_rf24"}
        if not label or radios[name] not in hubs:
            raise CompareError(f"{name}: unknown type name or radio {radios[name]}")
        classes[name] = (hubs[radios[name]], label[1])
    prefixes = {}
    for prefix in range(0x10000):
        owner = next((name for name, rule in rules if rule(prefix << 32)), None)
        if owner:
            prefixes[f"{prefix:04X}"] = owner
    table = re.search(
        r"devInfo\[\]\s*=\s*\{(.*?)\n\};", show("parser/DevInfoParser.cpp"), re.DOTALL
    )
    models = set(re.findall(r'"([A-Z]+-\d+[^"]*)"', table[1])) if table else set()
    if not models:
        raise CompareError("no models found in DevInfoParser.cpp")
    return prefixes, classes, models


def our_families():
    sys.path.insert(0, str(REPO / "components"))
    from hoymiles_dtu_base import FAMILIES  # noqa: PLC0415 - needs the path above

    return FAMILIES


def class_name(family):
    return f"{family.kind}_{family.channels}CH{family.version}"


def by_class(prefixes):
    groups = defaultdict(list)
    for prefix, name in sorted(prefixes.items()):
        groups[name].append(prefix)
    return sorted(groups.items())


def shorten(prefixes, limit=12):
    text = " ".join(prefixes[:limit])
    return text + (f" ... ({len(prefixes)} in all)" if len(prefixes) > limit else "")


def compare(theirs, classes, models, families):
    """Return (differences, notes) as lists of lines."""
    found, notes = [], []
    ours = {p.upper(): class_name(f) for f in families for p in f.prefixes}
    missing = {p: c for p, c in theirs.items() if p not in ours}
    for name, group in by_class(missing):
        hub, label = classes[name]
        line = (
            f"{name} ({label}, {hub}): {shorten(group, 4 if name[:3] == 'HM_' else 12)}"
        )
        if name.startswith(OUT_OF_SCOPE):
            notes.append(f"out of scope: {line}")
        elif name.startswith("HM_"):
            notes.append(f"wide HM bitmask, we list prefixes explicitly: {line}")
        else:
            found.append(f"only in OpenDTU: {line}")
    for prefix, name in sorted(ours.items()):
        if prefix not in theirs:
            found.append(f"only here: {prefix} ({name})")
        elif theirs[prefix] != name:
            found.append(f"{prefix}: OpenDTU says {theirs[prefix]}, we say {name}")
    known = defaultdict(set)
    for family in families:
        name, watts = class_name(family), set(family.models.split("/"))
        known[family.kind] |= watts
        if name not in classes:
            found.append(f"no OpenDTU class for {family.name} ({name})")
            continue
        hub, label = classes[name]
        if hub != family.hub:
            found.append(f"{name}: OpenDTU uses {hub}, we use {family.hub}")
        their_watts = set(re.search(r"-([\d/]+)", label)[1].split("/"))
        if their_watts != watts:
            found.append(f"{name}: OpenDTU models {label}, ours {family.models}")
    for model in sorted(models):
        kind, watts = re.match(r"([A-Z]+)-(\d+)", model).groups()
        if kind != OUT_OF_SCOPE and watts not in known[SAME_AS.get(kind, kind)]:
            found.append(f"model in OpenDTU's devInfo table but not here: {model}")
    return found, notes


def changes(old, new):
    """What OpenDTU itself changed between two opendtu_inverters() results."""
    lines = []
    for title, before, after in (
        ("no longer matched", old[0], new[0]),
        ("newly matched", new[0], old[0]),
    ):
        gone = {p: c for p, c in before.items() if p not in after}
        lines += [f"{title}: {name}: {shorten(g)}" for name, g in by_class(gone)]
    lines += [
        f"{p}: {old[0][p]} -> {c}"
        for p, c in sorted(new[0].items())
        if old[0].get(p, c) != c
    ]
    for name in sorted(old[1].keys() | new[1].keys()):
        if old[1].get(name) != new[1].get(name):
            lines.append(f"{name}: {old[1].get(name)} -> {new[1].get(name)}")
    lines += [f"model removed: {m}" for m in sorted(old[2] - new[2])]
    lines += [f"model added: {m}" for m in sorted(new[2] - old[2])]
    return lines


def section(title, lines):
    print(f"\n{title}")
    print("\n".join(f"  - {line}" for line in lines) or "  none")


def main():
    parser = argparse.ArgumentParser(description="Compare inverter lists with OpenDTU.")
    parser.add_argument("checkout", type=Path)
    parser.add_argument("--ref", default="HEAD", help="OpenDTU version to compare")
    parser.add_argument("--since", help="also list what OpenDTU changed since this ref")
    args = parser.parse_args()
    try:
        commit = git(args.checkout, "log", "-1", "--format=%h %cs", args.ref).strip()
        new = opendtu_inverters(args.checkout, args.ref)
        found, notes = compare(*new, our_families())
        moved = (
            changes(opendtu_inverters(args.checkout, args.since), new)
            if args.since
            else []
        )
    except CompareError as err:
        print(f"cannot compare: {err}", file=sys.stderr)
        return 2
    print(f"OpenDTU {args.ref} ({commit}) against {REPO}")
    section("Differences to look at", found)
    section("Known differences, by design", notes)
    if args.since:
        section(f"Changed in OpenDTU since {args.since}", moved)
    return 1 if found or moved else 0


if __name__ == "__main__":
    sys.exit(main())
