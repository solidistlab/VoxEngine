"""Show a hollow shape expanding at constant speed."""
import argparse
from pathlib import Path

from voxengine import Field, write_slice_png, write_vtk


def main(output: Path) -> None:
    shape = (129, 97, 81)
    spacing = 0.5
    left = Field.sphere(shape, (23, 24, 20), 13, spacing)
    right = Field.sphere(shape, (41, 24, 20), 13, spacing)
    cavity = Field.sphere(shape, (32, 24, 20), 7, spacing)
    before = left.union(right).difference(cavity)
    after = before.evolve(speed=0.75, duration=2)

    output.mkdir(parents=True, exist_ok=True)
    for name, field in (("before", before), ("after", after)):
        write_slice_png(field, output / f"{name}.png", scale=5)
        write_vtk(field, output / f"{name}.vtk")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
