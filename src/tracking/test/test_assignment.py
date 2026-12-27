"""与 fusion 共用边界输入，分别保留各自的未匹配代价语义。"""
import csv
from pathlib import Path

import numpy as np
import pytest

from tracking.association import assign


def assignment_cases():
    path = Path(__file__).resolve().parents[3] / "tests/fixtures/assignment.csv"
    with path.open(newline="", encoding="utf-8") as stream:
        yield from csv.DictReader(stream)


@pytest.mark.parametrize("case", assignment_cases(), ids=lambda c: c["name"])
def test_shared_assignment_cases(case):
    rows, cols = int(case["rows"]), int(case["cols"])
    costs = np.array(case["costs"].split(), dtype=float).reshape(rows, cols)
    result = [-1] * rows
    for row, col in assign(costs, "hungarian", 1.0):
        result[row] = col
    assert result == list(map(int, case["expected_python"].split()))
