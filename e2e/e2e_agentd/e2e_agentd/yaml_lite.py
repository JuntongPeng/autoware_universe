"""Minimal zero-dependency YAML subset parser for model.yaml manifests."""

from __future__ import annotations

from pathlib import Path
from typing import Any


def _strip_comment(line: str) -> str:
    in_single = False
    in_double = False
    escaped = False
    for idx, ch in enumerate(line):
        if escaped:
            escaped = False
            continue
        if ch == "\\" and in_double:
            escaped = True
            continue
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            return line[:idx]
    return line


def _split_inline_items(text: str) -> list[str]:
    items: list[str] = []
    cur: list[str] = []
    depth = 0
    in_single = False
    in_double = False
    for ch in text:
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif not in_single and not in_double:
            if ch in "[{":
                depth += 1
            elif ch in "]}":
                depth -= 1
            elif ch == "," and depth == 0:
                item = "".join(cur).strip()
                if item:
                    items.append(item)
                cur = []
                continue
        cur.append(ch)
    tail = "".join(cur).strip()
    if tail:
        items.append(tail)
    return items


def _parse_scalar(raw: str) -> Any:
    val = raw.strip()
    if not val:
        return None
    if (val.startswith('"') and val.endswith('"')) or (
        val.startswith("'") and val.endswith("'")
    ):
        return val[1:-1]
    if val.startswith("[") and val.endswith("]"):
        inner = val[1:-1].strip()
        if not inner:
            return []
        return [_parse_scalar(item) for item in _split_inline_items(inner)]
    if val.startswith("{") and val.endswith("}"):
        inner = val[1:-1].strip()
        if not inner:
            return {}
        out: dict[str, Any] = {}
        for item in _split_inline_items(inner):
            key, sep, rest = item.partition(":")
            if not sep:
                raise ValueError(f"Invalid inline mapping entry: {item!r}")
            out[key.strip().strip("\"'")] = _parse_scalar(rest)
        return out

    low = val.lower()
    if low in ("null", "none", "~"):
        return None
    if low == "true":
        return True
    if low == "false":
        return False
    try:
        if val.startswith(("0x", "0X")):
            return int(val, 16)
        return int(val)
    except ValueError:
        pass
    try:
        return float(val)
    except ValueError:
        return val


def _split_key_value(content: str) -> tuple[str, str]:
    in_single = False
    in_double = False
    for idx, ch in enumerate(content):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == ":" and not in_single and not in_double:
            if idx + 1 == len(content) or content[idx + 1] == " ":
                return content[:idx].strip().strip("\"'"), content[idx + 1 :].strip()
    raise ValueError(f"Expected key: value mapping line, got: {content!r}")


def loads(text: str) -> Any:
    tokens: list[tuple[int, str]] = []
    for raw_line in text.splitlines():
        cleaned = _strip_comment(raw_line).rstrip()
        if not cleaned.strip():
            continue
        indent = len(cleaned) - len(cleaned.lstrip(" "))
        tokens.append((indent, cleaned.lstrip(" ")))

    if not tokens:
        return {}

    def parse_block(idx: int, min_indent: int) -> tuple[Any, int]:
        indent, content = tokens[idx]
        if content.startswith("- ") or content == "-":
            return parse_list(idx, indent)
        return parse_dict(idx, indent)

    def parse_list(idx: int, list_indent: int) -> tuple[list[Any], int]:
        out: list[Any] = []
        while idx < len(tokens):
            indent, content = tokens[idx]
            if indent < list_indent or (
                indent == list_indent and not (content.startswith("- ") or content == "-")
            ):
                break
            if indent > list_indent:
                raise ValueError(f"Unexpected indentation in list at: {content!r}")
            rest = content[1:].strip()
            idx += 1
            if not rest:
                if idx < len(tokens) and tokens[idx][0] > list_indent:
                    child, idx = parse_block(idx, tokens[idx][0])
                    out.append(child)
                else:
                    out.append(None)
            elif ":" in rest and not rest.startswith(("{", "[", '"', "'")):
                try:
                    k, v = _split_key_value(rest)
                    item_dict: dict[str, Any] = {}
                    if v:
                        item_dict[k] = _parse_scalar(v)
                    elif idx < len(tokens) and tokens[idx][0] > list_indent + 1:
                        child, idx = parse_block(idx, tokens[idx][0])
                        item_dict[k] = child
                    else:
                        item_dict[k] = None
                    if idx < len(tokens) and tokens[idx][0] > list_indent:
                        sub_indent = tokens[idx][0]
                        if not tokens[idx][1].startswith("- "):
                            extra, idx = parse_dict(idx, sub_indent)
                            item_dict.update(extra)
                    out.append(item_dict)
                except ValueError:
                    out.append(_parse_scalar(rest))
            else:
                out.append(_parse_scalar(rest))
        return out, idx

    def parse_dict(idx: int, dict_indent: int) -> tuple[dict[str, Any], int]:
        out: dict[str, Any] = {}
        while idx < len(tokens):
            indent, content = tokens[idx]
            if indent < dict_indent:
                break
            if indent > dict_indent:
                raise ValueError(f"Unexpected indentation in dict at: {content!r}")
            if content.startswith("- "):
                break
            k, v = _split_key_value(content)
            idx += 1
            if v:
                out[k] = _parse_scalar(v)
            elif idx < len(tokens) and tokens[idx][0] > dict_indent:
                child, idx = parse_block(idx, tokens[idx][0])
                out[k] = child
            elif idx < len(tokens) and tokens[idx][0] == dict_indent and tokens[idx][1].startswith("- "):
                child, idx = parse_list(idx, dict_indent)
                out[k] = child
            else:
                out[k] = None
        return out, idx

    result, _ = parse_block(0, tokens[0][0])
    return result


def load_file(path: str | Path) -> Any:
    return loads(Path(path).read_text(encoding="utf-8"))
