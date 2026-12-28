from armctl.control.buffer import LatestValue


def test_empty_buffer_returns_none():
    buf: LatestValue[int] = LatestValue()
    assert buf.get() is None
    assert buf.age() is None


def test_buffer_keeps_latest():
    buf: LatestValue[int] = LatestValue()
    buf.set(1)
    buf.set(2)
    sample = buf.get()
    assert sample is not None and sample.data == 2
    assert buf.age() is not None and buf.age() >= 0
