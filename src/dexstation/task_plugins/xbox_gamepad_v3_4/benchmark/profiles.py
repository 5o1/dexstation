"""Load immutable-by-convention, versioned draft parameter records."""
import json
from pathlib import Path

PROFILE_DIR = Path(__file__).resolve().parent.parent / 'data/benchmark/profiles'


def load_profile(name='owner-same-group-draft-v1'):
    return json.loads((PROFILE_DIR / (name + '.json')).read_text())
