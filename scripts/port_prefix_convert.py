"""Convert direction SUFFIXES on module ports (clk_i, link_up_o, pad_io) to PREFIXES (i_clk, o_link_up, io_pad).

Usage:  python scripts/port_prefix_convert.py [--dry-run] file.sv [file.sv ...]

Collects every port declared with a direction suffix in the given files and renames exactly
those identifiers everywhere in the files (code and comments): declarations, uses, named
connections, hierarchical references and macro bodies. The rename is one-to-one, so it is
safe as long as no new name already exists; the script stops if one does.
New code: write ports with the prefix directly (docs/CODING_STYLE.md section 1.2).
"""

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import port_suffix_rename as parser  # noqa: E402  (module parsing helpers)

SUFFIX_TO_PREFIX = (("_io", "io_"), ("_i", "i_"), ("_o", "o_"))


def to_prefix(name):
    for suffix, prefix in SUFFIX_TO_PREFIX:
        if name.endswith(suffix):
            return prefix + name[: -len(suffix)]
    return None


def main():
    argument_parser = argparse.ArgumentParser()
    argument_parser.add_argument("--dry-run", action="store_true")
    argument_parser.add_argument("files", nargs="+", type=Path)
    args = argument_parser.parse_args()
    sources = {path: path.read_text(encoding="utf-8") for path in args.files}

    renames = {}
    for text in sources.values():
        code = parser.strip_comments_and_strings(text)
        for _name, header, _body in parser.find_modules(code):
            if not header:
                continue
            direction = None
            for item in parser.split_top_level(code[header[0]:header[1]]):
                keyword = re.match(r"\s*(input|output|inout)\b", item)
                if keyword:
                    direction = keyword.group(1)
                if direction is None:      # names after a direction keyword inherit it ("input a, b")
                    continue
                without_dims = re.sub(r"\[[^\]]*\]", " ", item).split("=")[0]
                identifiers = re.findall(r"[A-Za-z_]\w*", without_dims)
                if identifiers and to_prefix(identifiers[-1]):
                    renames[identifiers[-1]] = to_prefix(identifiers[-1])

    existing = set()
    for text in sources.values():
        existing.update(re.findall(r"[A-Za-z_]\w*", text))
    clashes = sorted(new for new in renames.values() if new in existing)
    if clashes:
        sys.exit(f"new names already in use, nothing changed: {clashes[:20]}")

    pattern = re.compile(r"(?<![\w$`])(" + "|".join(sorted(map(re.escape, renames), key=len, reverse=True)) + r")(?!\w)")
    print(f"{len(renames)} port names")
    for path, text in sources.items():
        new = pattern.sub(lambda match: renames[match.group(1)], text)
        if new != text:
            print(f"rewrote {path}")
            if not args.dry_run:
                path.write_text(new, encoding="utf-8")


if __name__ == "__main__":
    main()
