"""Rename every module port to carry a direction suffix: _i (input), _o (output), _io (inout).

Usage:  python scripts/port_suffix_rename.py [--dry-run] file.sv [file.sv ...]

For every module defined in the given files (ANSI port lists), the tool
  1. renames the port declarations and every use inside that module's body,
  2. renames the named connections `.port(...)` of every instance of that module,
  3. renames hierarchical references `inst.port` / `inst.child.port` that end on a port.
Comments and string literals are never touched. Ports that already end in _i/_o/_io
are left alone, so the tool can be run again safely.
"""

import argparse
import re
import sys
from pathlib import Path

KEYWORD_DIRECTIONS = {"input": "_i", "output": "_o", "inout": "_io"}
SUFFIXES = ("_i", "_o", "_io")


def split_code(text):
    """Split source into (is_code, chunk) pieces; comments and strings are not code."""
    pieces, index, start = [], 0, 0
    length = len(text)
    while index < length:
        if text.startswith("//", index):
            end = text.find("\n", index)
            end = length if end < 0 else end
        elif text.startswith("/*", index):
            end = text.find("*/", index + 2)
            end = length if end < 0 else end + 2
        elif text[index] == '"':
            end = index + 1
            while end < length and text[end] != '"':
                end += 2 if text[end] == "\\" else 1
            end = min(end + 1, length)
        else:
            index += 1
            continue
        if index > start:
            pieces.append((True, text[start:index]))
        pieces.append((False, text[index:end]))
        index = start = end
    if start < length:
        pieces.append((True, text[start:]))
    return pieces


def strip_comments_and_strings(text):
    """Same length as text, with comments/strings blanked (keeps offsets valid)."""
    return "".join(chunk if is_code else re.sub(r"[^\n]", " ", chunk) for is_code, chunk in split_code(text))


def preprocessor_views(code):
    """Two same-length views of blanked code: `ifdef branches active, and `else branches active."""
    views = []
    for keep_if_branch in (True, False):
        out, stack = [], []   # stack of "this branch is active"
        for line in code.splitlines(keepends=True):
            directive = re.match(r"\s*`(ifdef|ifndef|else|elsif|endif)\b", line)
            active = all(stack)
            if directive:
                kind = directive.group(1)
                if kind in ("ifdef", "ifndef"):
                    stack.append(keep_if_branch)
                elif kind in ("else", "elsif"):
                    stack[-1] = not stack[-1]
                elif kind == "endif":
                    stack.pop()
                out.append(re.sub(r"[^\n]", " ", line))
            else:
                out.append(line if active else re.sub(r"[^\n]", " ", line))
        views.append("".join(out))
    return views


def matching_paren(code, open_index):
    """Index of the ')' matching the '(' at open_index."""
    depth = 0
    for index in range(open_index, len(code)):
        if code[index] == "(":
            depth += 1
        elif code[index] == ")":
            depth -= 1
            if depth == 0:
                return index
    raise ValueError("unbalanced parentheses")


def split_top_level(text):
    """Split on commas that are not inside (), [] or {}."""
    items, depth, current = [], 0, []
    for char in text:
        if char in "([{":
            depth += 1
        elif char in ")]}":
            depth -= 1
        if char == "," and depth == 0:
            items.append("".join(current))
            current = []
        else:
            current.append(char)
    items.append("".join(current))
    return items


MODULE_RE = re.compile(r"\bmodule\s+(\w+)")


def find_modules(code):
    """Yield (name, header_port_list_span, body_span) for every module in blanked code."""
    for match in MODULE_RE.finditer(code):
        name = match.group(1)
        position = match.end()
        end_match = re.compile(r"\bendmodule\b").search(code, position)
        module_end = end_match.end() if end_match else len(code)
        # skip package imports and the parameter list
        while True:
            rest = code[position:]
            skipped = re.match(r"\s*import\s+[^;]*;", rest)
            if skipped:
                position += skipped.end()
                continue
            parameters = re.match(r"\s*#\s*\(", rest)
            if parameters:
                position = matching_paren(code, position + parameters.end() - 1) + 1
                continue
            break
        rest = code[position:]
        ports = re.match(r"\s*\(", rest)
        if not ports:
            yield name, None, (position, module_end)
            continue
        open_index = position + ports.end() - 1
        close_index = matching_paren(code, open_index)
        yield name, (open_index + 1, close_index), (close_index + 1, module_end)


def parse_ports(port_text):
    """Map port name -> new name from an ANSI port list (blanked code)."""
    renames, direction = {}, None
    for item in split_top_level(port_text):
        item = item.strip()
        if not item:
            continue
        first = re.match(r"(input|output|inout)\b", item)
        if first:
            direction = first.group(1)
        if direction is None:
            continue
        without_dims = re.sub(r"\[[^\]]*\]", " ", item)
        without_default = without_dims.split("=")[0]
        identifiers = re.findall(r"[A-Za-z_]\w*", without_default)
        if not identifiers:
            continue
        name = identifiers[-1]
        if name.endswith(SUFFIXES):
            continue
        renames[name] = name + KEYWORD_DIRECTIONS[direction]
    return renames


def rename_identifiers(code, renames):
    """Rename bare identifiers (not preceded by '.', '$', '`', '\\' or a word char)."""
    if not renames:
        return code
    pattern = re.compile(r"(?<![\w.$`\\'])(" + "|".join(sorted(map(re.escape, renames), key=len, reverse=True)) + r")(?!\w)")
    return pattern.sub(lambda match: renames[match.group(1)], code)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("files", nargs="+", type=Path)
    args = parser.parse_args()

    sources = {path: path.read_text(encoding="utf-8") for path in args.files}

    # pass 1: every module's port renames and instance map
    module_ports, module_instances = {}, {}
    for path, text in sources.items():
        code = strip_comments_and_strings(text)
        for name, header, body in find_modules(code):
            module_ports[name] = parse_ports(code[header[0]:header[1]]) if header else {}
    instance_re = re.compile(r"(?m)^\s*(" + "|".join(map(re.escape, module_ports)) + r")\b\s*")
    for path, text in sources.items():
        full_code = strip_comments_and_strings(text)
        for name, header, body in find_modules(full_code):
            instances = {}
            for code in preprocessor_views(full_code):
                for match in instance_re.finditer(code, body[0], body[1]):
                    position = match.end()
                    parameters = re.match(r"#\s*\(", code[position:])
                    if parameters:
                        position = matching_paren(code, position + parameters.end() - 1) + 1
                    instance = re.match(r"\s*(\w+)\s*(\[[^\]]*\]\s*)?\(", code[position:])
                    if instance:
                        open_index = position + instance.end() - 1
                        key = instance.group(1)
                        if key in instances and instances[key][0] != match.group(1):
                            key = key + "@" + match.group(1)   # same instance name, other `ifdef branch
                        instances[key] = (match.group(1), open_index, matching_paren(code, open_index))
            module_instances[(path, name)] = instances

    for name, renames in sorted(module_ports.items()):
        if renames:
            print(f"{name}: {len(renames)} ports")

    # pass 2: rewrite, code chunks only, per module region
    for path, text in sources.items():
        code = strip_comments_and_strings(text)
        edits = []   # (start, end, new_text) on the original text, code-only regions
        for name, header, body in find_modules(code):
            renames = module_ports.get(name, {})
            instances = module_instances.get((path, name), {})
            region_start = header[0] if header else body[0]
            edits.append((region_start, body[1], renames, instances))
        result, cursor = [], 0
        for region_start, region_end, renames, instances in sorted(edits):
            result.append(text[cursor:region_start])
            region = text[region_start:region_end]
            # connection-list port names per instance, keyed by absolute offset of '('
            connection_spans = [(module, open_index - region_start, close_index - region_start)
                                 for module, open_index, close_index in instances.values()]
            region_pieces, offset = [], 0
            for is_code, chunk in split_code(region):
                original_length = len(chunk)
                if is_code:
                    # named connections inside instance port lists (original offsets, so first)
                    def connection(match, chunk_offset=offset):
                        absolute = chunk_offset + match.start()
                        for module, open_index, close_index in connection_spans:
                            if open_index < absolute < close_index:
                                port = match.group(1)
                                new = module_ports[module].get(port)
                                if new:
                                    return "." + new + match.group(2)
                        return match.group(0)
                    chunk = re.sub(r"\.(\w+)(\s*\()", connection, chunk)
                    chunk = rename_identifiers(chunk, renames)
                    # hierarchical references inst.port / inst.child.port
                    def hierarchical(match):
                        parts = match.group(0).split(".")
                        module_key = (path, name)
                        current = instances
                        for index, part in enumerate(parts[:-1]):
                            if part not in current:
                                return match.group(0)
                            module = current[part][0]
                            current = next((v for (p, n), v in module_instances.items() if n == module), {})
                            if index == len(parts) - 2:
                                new = module_ports[module].get(parts[-1])
                                if new:
                                    parts[-1] = new
                                    return ".".join(parts)
                        return match.group(0)
                    chunk = re.sub(r"(?<![\w.$])[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)+", hierarchical, chunk)
                region_pieces.append(chunk)
                offset += original_length
            result.append("".join(region_pieces))
            cursor = region_end
        result.append(text[cursor:])
        new_source = "".join(result)
        if new_source != text:
            print(f"rewrote {path}")
            if not args.dry_run:
                path.write_text(new_source, encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
