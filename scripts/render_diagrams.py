#!/usr/bin/env python3
"""Render Graphviz .dot architecture diagrams to SVG and PNG."""

from pathlib import Path
import shutil
import subprocess
import sys


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    diagrams_dir = root / "docs" / "diagrams"
    if not diagrams_dir.exists():
        print("No docs/diagrams directory found.")
        return 0

    dot_bin = shutil.which("dot")
    if not dot_bin:
        print("Graphviz 'dot' binary not installed; cannot render diagrams.", file=sys.stderr)
        return 1

    dot_files = sorted(diagrams_dir.glob("*.dot"))
    if not dot_files:
        print("No .dot files found in docs/diagrams.")
        return 0

    for dot_file in dot_files:
        svg_out = dot_file.with_suffix(".svg")
        png_out = dot_file.with_suffix(".png")
        subprocess.run([dot_bin, "-Tsvg", str(dot_file), "-o", str(svg_out)], check=True)
        subprocess.run([dot_bin, "-Tpng", str(dot_file), "-o", str(png_out)], check=True)
        print(f"Rendered {dot_file.name} -> {svg_out.name}, {png_out.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
