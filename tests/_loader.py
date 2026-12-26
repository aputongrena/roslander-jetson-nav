# -*- coding: utf-8 -*-
"""Offline AST loader helpers so unit tests run without ROS, CUDA, or Jetson."""
import ast
import os

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def repo_path(*parts):
    """Return an absolute path inside the repository root."""
    return os.path.join(REPO_ROOT, *parts)


def read_text(*parts):
    """Read a UTF-8 text file from the repository."""
    with open(repo_path(*parts), "r", encoding="utf-8") as fh:
        return fh.read()


def load_symbols(rel_parts, names, namespace):
    """Extract top-level functions/classes from a Python file via AST and exec them.

    This avoids executing top-level ROS / pycuda / TensorRT imports.
    """
    source = read_text(*rel_parts)
    tree = ast.parse(source, filename=repo_path(*rel_parts))
    selected = []
    wanted = set(names)
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in wanted:
            selected.append(node)
    missing = wanted - set(n.name for n in selected)
    if missing:
        raise AssertionError("Missing AST symbols %s in %s" % (sorted(missing), "/".join(rel_parts)))
    mod = ast.Module(body=selected, type_ignores=[])
    code = compile(mod, filename=repo_path(*rel_parts), mode="exec")
    exec(code, namespace)
    return namespace
