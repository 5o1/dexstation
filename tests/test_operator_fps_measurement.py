"""The opt-in sampler must discard torn mmap headers before parsing JSON."""
import importlib.util
import struct

from helpers import ROOT


def test_measurement_discards_a_header_replaced_during_copy():
    spec=importlib.util.spec_from_file_location('measure_stream_fps',ROOT/'scripts/measure_stream_fps.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    class RacingBuffer(bytearray):
        def __getitem__(self,key):
            value=super().__getitem__(key)
            if isinstance(key,slice):struct.pack_into('<Q',self,0,4)
            return value
    memory=RacingBuffer(64)
    struct.pack_into('<Q',memory,0,2)
    struct.pack_into('!I',memory,16,4)
    memory[20:24]=b'BAD!'
    assert module.frame_metadata(memory,2) is None
    stable=bytearray(memory)
    stable[20:24]=b'null'
    assert module.frame_metadata(stable,4) is None
    stable[20:24]=b'{ } '
    assert module.frame_metadata(stable,4)=={}
