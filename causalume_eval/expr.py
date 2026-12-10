"""Tiny, safe arithmetic for scenario values such as "0.6 + ${load_overhang_m}".

Only numbers, parameter references, + - * / and parentheses are allowed. Nothing else is
evaluated, so a scenario file can never run code.
"""
from __future__ import annotations

import ast
import re
from typing import Any, Mapping

_REF = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}")


class ExprError(ValueError):
    pass


def references(value: Any) -> set[str]:
    return set(_REF.findall(value)) if isinstance(value, str) else set()


def resolve(value: Any, params: Mapping[str, float]) -> Any:
    """Numbers pass through; strings with ${name} references are evaluated with params."""
    if isinstance(value, bool) or value is None:
        return value
    if isinstance(value, (int, float)):
        return float(value)
    if not isinstance(value, str):
        return value
    if not _REF.search(value) and not re.fullmatch(r"[\d\s.+\-*/()eE]+", value):
        return value  # a plain label, not an expression

    def sub(m: re.Match[str]) -> str:
        name = m.group(1)
        if name not in params:
            raise ExprError(f"unknown parameter ${{{name}}}")
        return repr(float(params[name]))

    return _eval(ast.parse(_REF.sub(sub, value), mode="eval").body)


def _eval(node: ast.AST) -> float:
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
        return float(node.value)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        v = _eval(node.operand)
        return -v if isinstance(node.op, ast.USub) else v
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.Sub, ast.Mult, ast.Div)):
        a, b = _eval(node.left), _eval(node.right)
        if isinstance(node.op, ast.Add):
            return a + b
        if isinstance(node.op, ast.Sub):
            return a - b
        if isinstance(node.op, ast.Mult):
            return a * b
        if b == 0:
            raise ExprError("division by zero")
        return a / b
    raise ExprError("only numbers, ${parameters} and + - * / ( ) are allowed")
