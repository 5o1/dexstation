"""Derive the sole WP10 exception to frozen scene identity; never rewrite R0."""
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


def derive_scene(expected):
    """Prove both digests from referenced bytes before replacing only digests."""
    value=copy.deepcopy(expected)
    directory=ROOT/'src/dexstation/examples/ar5_g20/data'
    old_profile=json.loads(value['frozen']['workbench_text'])
    new_profile=json.loads((directory/'workbench.json').read_text())
    old_digest=old_profile['manifest']['sha256']
    current_digest=new_profile['manifest']['sha256']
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
