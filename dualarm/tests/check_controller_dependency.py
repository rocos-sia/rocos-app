"""Check the App's actual Linux loader resolution, without starting a controller."""

import argparse
import subprocess
from pathlib import Path


def resolve(binary):
    output = subprocess.check_output(["ldd", binary], text=True)
    if "not found" in output:
        raise RuntimeError(output)
    libraries = [
        Path(line.split()[2]).resolve(strict=True)
        for line in output.splitlines()
        if line.strip().startswith("librobot.so")
    ]
    if len(libraries) != 1:
        raise RuntimeError(f"expected one controller dependency in {binary}: {libraries}")
    return libraries[0]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("controller", type=Path)
    args = parser.parse_args()
    actual = resolve(args.binary)
    expected = args.controller.resolve(strict=True)
    if actual != expected:
        raise RuntimeError(f"wrong robot library: {actual}, expected {expected}")
    print(actual)
