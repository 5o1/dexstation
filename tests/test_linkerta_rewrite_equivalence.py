"""Exact baseline replay with fake CAN, sysfs-independent clocks and graph stubs."""
import gzip
import importlib.util
import json
from pathlib import Path

import pytest

from dexstation.inputs import linkerta_reader


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    'linkerta_equivalence', ROOT / 'scripts/research/linkerta_equivalence.py')
replay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(replay)
with gzip.open(ROOT / 'tests/fixtures/linkerta_equivalence/4dbb537.json.gz', 'rt') as stream:
    FIXTURE = json.load(stream)
with gzip.open(ROOT / 'tests/fixtures/linkerta_equivalence/w2-measurement-stamps.json.gz', 'rt') as stream:
    MEASUREMENT_EXPECTATIONS = json.load(stream)


# These historical fixtures deliberately encode the superseded jump policy.
# The wrap, cutoff, and recovery behavior is tested in test_linkerta_reader.py.
UNCHANGED = [r for r in FIXTURE['records']
             if r['case']['name'] != 'jumps-interleaving-recovery'
             and not r['case']['name'].startswith('seeded-stream-')]


@pytest.mark.parametrize('record', UNCHANGED, ids=lambda r: r['case']['name'])
def test_baseline_exact(record):
    case = record['case']
    expected = MEASUREMENT_EXPECTATIONS.get(case['name'], record['expected'])
    assert replay.execute(linkerta_reader, case) == expected
