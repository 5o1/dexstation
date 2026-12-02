import os
import stat

from dexstation.render.auxiliary_views import auxiliary_shader


def _read_only(path):
    for root, dirs, files in os.walk(path, topdown=False):
        for name in files:
            os.chmod(os.path.join(root, name), stat.S_IRUSR | stat.S_IRGRP | stat.S_IROTH)
        for name in dirs:
            os.chmod(os.path.join(root, name), stat.S_IRUSR | stat.S_IXUSR | stat.S_IRGRP | stat.S_IXGRP)
    os.chmod(path, stat.S_IRUSR | stat.S_IXUSR)


def test_auxiliary_shader_patches_a_pack_from_a_read_only_root(tmp_path):
    pack = tmp_path / 'resources' / 'shader_pack'
    (pack / 'default').mkdir(parents=True)
    (pack / 'common').mkdir()
    (pack / 'default' / 'composite0.frag').write_text('void main() {\n  outColor = vec4(1.0);\n}\n')
    (pack / 'common' / 'lights.glsl').write_text('// lights\n')
    _read_only(tmp_path / 'resources')
    try:
        out = auxiliary_shader(tmp_path / 'work', [7], '#102030', source=pack / 'default')
        text = (out / 'composite0.frag').read_text()
        assert 'seg.y == 0u || seg.y == 7u' in text
        assert (tmp_path / 'work' / 'common' / 'lights.glsl').read_text() == '// lights\n'
        # A second session reuses the work directory and must be able to patch again.
        auxiliary_shader(tmp_path / 'work', [7], '#102030', source=pack / 'default')
    finally:
        for root, dirs, files in os.walk(tmp_path / 'resources'):
            os.chmod(root, stat.S_IRWXU)
            for name in files:
                os.chmod(os.path.join(root, name), stat.S_IRUSR | stat.S_IWUSR)
