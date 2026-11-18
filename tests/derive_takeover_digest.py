"""Derive takeover-only bench identity changes; never rewrite R0 fixtures."""
import copy
import hashlib
import json

from helpers import ROOT
from dexstation.profiles.compose import profile_digest, referenced_files, _digest

# Exact bytes of the prior public bench profile, including its final newline.
OLD_TAKEOVER = '''{
  "schema": "dexhand-takeover-v1",
  "parts": [
    "left_arm",
    "right_arm"
  ],
  "match_tolerance_deg": 10.0,
  "match_dwell_s": 0.5,
  "deviation_budget_deg": 45.0,
  "on_limit": "hold"
}
'''.encode()


# Exact WP10 v2 bytes at the base revision, independent of the current v3 file.
WP10_TAKEOVER = '''{
  "schema": "dexhand-takeover-v2",
  "parts": [
    "left_arm",
    "right_arm"
  ],
  "match_position_m": 0.05,
  "match_orientation_rad": 0.3490658503988659,
  "match_dwell_s": 0.5,
  "deviation_budget_m": 0.1,
  "on_limit": "hold",
  "provisional": true
}
'''.encode()
WP10_DIGEST = '7b77edbda03a0664795b5b32f901fdfeb96698c73495570290a50fb27a7b0e41'


def derive_scene(expected):
    """Prove both digests from referenced bytes before replacing only digests."""
    value=copy.deepcopy(expected)
    directory=ROOT/'src/dexstation/examples/ar5_g20/data'
    old_profile=json.loads(value['frozen']['workbench_text'])
    new_profile=json.loads((directory/'workbench.json').read_text())
    old_digest=old_profile['manifest']['sha256']
    current_digest=new_profile['manifest']['sha256']
    if old_profile == new_profile:
        # Goldens refreshed through DEXSTATION_UPDATE_GOLDEN already contain
        # the current takeover and fixture reference digests.
        assert profile_digest(new_profile,directory)==current_digest
        return value
    expected_profile=copy.deepcopy(old_profile)
    expected_profile['manifest']['sha256']=current_digest
    assert expected_profile==new_profile, 'Only the manifest digest may change in the bench profile'
    content=copy.deepcopy(old_profile);content['manifest'].pop('sha256')
    content['referenced_files']=referenced_files(old_profile,directory)
    content['referenced_files'][old_profile['takeover']]=hashlib.sha256(OLD_TAKEOVER).hexdigest()
    resources=json.loads((directory/'sources/external_resources.json').read_text())['resources']
    content['external_assets']={r['id']:{'revision':r.get('revision',r.get('version')),
        'files':{f['path']:f['sha256'] for f in r.get('files',[]) if 'sha256' in f}} for r in resources}
    assert _digest(content)==old_digest, 'Frozen digest must derive from the old takeover bytes'
    content['referenced_files'][old_profile['takeover']]=hashlib.sha256(WP10_TAKEOVER).hexdigest()
    assert _digest(content)==WP10_DIGEST, 'WP10 digest must derive from its exact v2 bytes'
    assert profile_digest(new_profile,directory)==current_digest
    assert value['identity']['workbench']['sha256']==old_digest
    assert value['workbench']['manifest']['sha256']==old_digest
    old_file_digest=hashlib.sha256(OLD_TAKEOVER).hexdigest()
    assert value['frozen']['workbench_referenced_files']['takeover.json']==old_file_digest
    value['frozen']['workbench_referenced_files']['takeover.json']=hashlib.sha256((directory/'takeover.json').read_bytes()).hexdigest()
    value['identity']['workbench']['sha256']=current_digest
    value['workbench']['manifest']['sha256']=current_digest
    # Preserve the frozen text's exact canonical representation.
    value['frozen']['workbench_text']=value['frozen']['workbench_text'].replace(old_digest,current_digest)
    return value
