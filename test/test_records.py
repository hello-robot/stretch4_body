"""Stretch records on disk: chunks found by time through the index, a torn chunk cut off
after a power cut, and the oldest days dropped at the size cap."""
import os

from stretch4_body.core import records

DAY0 = 1_762_560_000_000_000   # 2025-11-08 00:00 UTC


def rec(t, kind=1):
    return records.record(kind, t, b'\x03\x00')


def test_chunks_are_found_by_time_through_the_index(tmp_path):
    d = records.DayFiles(str(tmp_path))
    d.write_chunk([rec(DAY0 + 1_000_000), rec(DAY0 + 1_500_000)])
    d.write_chunk([rec(DAY0 + 2_000_000), rec(DAY0 + 2_900_000, kind=2)])
    d.write_chunk([rec(DAY0 + 86_400_000_000 + 10)])
    assert os.path.getsize(d.index_path('20251108')) == 2 * records.INDEX.size
    got = d.read(DAY0 + 1_400_000, DAY0 + 2_100_000)
    assert [t - DAY0 for _, t, _ in got] == [1_500_000, 2_000_000]
    assert len(d.read(DAY0, DAY0 + 2 * 86_400_000_000)) == 5
    assert [k for k, _, _ in d.read(DAY0, DAY0 + 3_000_000, kinds={2})] == [2]


def test_a_torn_chunk_is_cut_off_and_the_index_rebuilt(tmp_path):
    d = records.DayFiles(str(tmp_path))
    d.write_chunk([rec(DAY0 + 1)])
    whole = os.path.getsize(d.data_path('20251108'))
    with open(d.data_path('20251108'), 'ab') as f:
        f.write(records.CHUNK.pack(records.CHUNK_MAGIC, 1, 0, 500, DAY0 + 2, DAY0 + 3, 9) + b'\x00' * 10)
    os.remove(d.index_path('20251108'))
    d.repair('20251108')
    assert os.path.getsize(d.data_path('20251108')) == whole
    d.write_chunk([rec(DAY0 + 4)])
    assert [t - DAY0 for _, t, _ in d.read(DAY0, DAY0 + 10)] == [1, 4]


def test_damaged_record_is_skipped():
    good = records.encode(5, 7, b'abc')
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    assert records.read_all(bytes(bad) + good) == [(5, 7, b'abc')]


def test_oldest_days_go_first_and_today_stays(tmp_path):
    d = records.DayFiles(str(tmp_path))
    for day in range(3):
        d.write_chunk([records.record(1, DAY0 + day * 86_400_000_000, b'x' * 1000)])
    d.trim(2500, keep_day='20251110')
    assert sorted(os.listdir(tmp_path)) == ['records-20251109.sr', 'records-20251109.srx',
                                           'records-20251110.sr', 'records-20251110.srx']
    d.trim(0, keep_day='20251110')
    assert sorted(os.listdir(tmp_path)) == ['records-20251110.sr', 'records-20251110.srx']
