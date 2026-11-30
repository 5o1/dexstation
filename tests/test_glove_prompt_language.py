"""Glove-recording prompts: English by default, Chinese when the site selects it."""
import json

import pytest

from dexstation.inputs import glove_recording as glove


def test_every_protocol_step_has_both_languages():
    names = [name for name, _ in glove.PROTOCOL]
    for table in glove.PROMPT_LANGUAGES.values():
        assert all(table.get(name) for name in names)
    assert all('：' in glove.PROMPTS_ZH[name] for name in names)  # spoken title before the full-width colon


def test_default_language_is_english():
    status = glove.guide_status('recording', 0.)
    assert status['language'] == 'en' and status['prompt'] == glove.PROMPTS['open']


def test_site_key_selects_chinese_for_status_and_next_prompt(tmp_path, monkeypatch):
    path = tmp_path / 'site.json'
    path.write_text(json.dumps({'collection': {'glove_prompt_language': 'zh'}}))
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(path))
    from dexstation.config import site
    if hasattr(site.load_site, 'cache_clear'):
        site.load_site.cache_clear()
    status = glove.guide_status('recording', 9.)  # second step (fist)
    assert status['spoken_prompt'] == 'Fist'
    assert status['language'] == 'zh'
    assert status['prompt'] == glove.PROMPTS_ZH['fist'] and status['next_prompt'] == glove.PROMPTS_ZH['curl_thumb']


def test_unknown_language_is_rejected(tmp_path, monkeypatch):
    path = tmp_path / 'site.json'
    path.write_text(json.dumps({'collection': {'glove_prompt_language': 'fr'}}))
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(path))
    from dexstation.config import site
    if hasattr(site.load_site, 'cache_clear'):
        site.load_site.cache_clear()
    with pytest.raises(ValueError):
        glove.guide_status('recording', 0.)
