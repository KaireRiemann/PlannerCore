"""Offline proof of the persistent six-neighbor frontier rule. No ROS dependencies."""
import random
import sqlite3
import tempfile
from pathlib import Path

N = 16
UNKNOWN, FREE, OCCUPIED = range(3)
STATE_BYTES = N**3 // 4
FLAG_BYTES = N**3 // 8


def neighbors(g):
    for axis in range(3):
        for sign in (-1, 1):
            p = list(g)
            p[axis] += sign
            yield tuple(p)


def address(g):
    block = tuple(v // N for v in g)
    x, y, z = (v % N for v in g)
    return block, x + N * (y + N * z)


def apply_batch(path, updates):
    # Reopen for every batch. Only the touched pages and their dependencies live
    # in this dictionary. Missing rows in this complete test DB mean unseen space.
    db = sqlite3.connect(path)
    pages = {}

    def page(b):
        if b not in pages:
            row = db.execute("SELECT states,flags FROM blocks WHERE x=? AND y=? AND z=?", b).fetchone()
            pages[b] = (bytearray(row[0]), bytearray(row[1])) if row else (
                bytearray(STATE_BYTES), bytearray(FLAG_BYTES))
        return pages[b]

    def state(g):
        b, i = address(g)
        return (page(b)[0][i // 4] >> (2 * (i % 4))) & 3

    try:
        with db:
            db.execute("BEGIN IMMEDIATE")
            dirty = set()
            for g, value in updates.items():
                if state(g) == value:
                    continue
                b, i = address(g)
                data = page(b)[0]
                shift = 2 * (i % 4)
                data[i // 4] = (data[i // 4] & ~(3 << shift)) | (value << shift)
                dirty.add(g)
                dirty.update(neighbors(g))

            modified = set()
            for g in dirty:
                b, i = address(g)
                flags = page(b)[1]
                mask = 1 << (i % 8)
                faces = {d for d, p in enumerate(neighbors(g))
                         if state(g) == FREE and state(p) == UNKNOWN}
                if faces:
                    flags[i // 8] |= mask
                else:
                    flags[i // 8] &= ~mask
                # Only deferred faces have extra state. A closed face loses its
                # deferral even if another face of this cell remains active.
                rows = db.execute("SELECT d FROM deferred WHERE x=? AND y=? AND z=?", g)
                for (d,) in rows.fetchall():
                    if d not in faces:
                        db.execute("DELETE FROM deferred WHERE x=? AND y=? AND z=? AND d=?",
                                   (*g, d))
                modified.add(b)

            for b in modified:
                data, flags = pages[b]
                if any(data):
                    count = sum(bin(v).count("1") for v in flags)
                    db.execute("INSERT OR REPLACE INTO blocks VALUES(?,?,?,?,?,?)",
                               (*b, data, flags, count))
                else:
                    db.execute("DELETE FROM blocks WHERE x=? AND y=? AND z=?", b)
    finally:
        db.close()


def read_index(path):
    db = sqlite3.connect(path)
    found = set()
    try:
        for x, y, z, flags, count in db.execute(
                "SELECT x,y,z,flags,nf FROM blocks WHERE nf>0"):
            before = len(found)
            for j, byte in enumerate(flags):
                while byte:
                    bit = byte & -byte
                    i = j * 8 + bit.bit_length() - 1
                    found.add((x*N + i % N, y*N + i//N % N, z*N + i//(N*N)))
                    byte -= bit
            assert len(found) - before == count
    finally:
        db.close()
    return found


def run(path):
    db = sqlite3.connect(path)
    db.executescript("""
        CREATE TABLE blocks(x INTEGER, y INTEGER, z INTEGER, states BLOB, flags BLOB,
                            nf INTEGER, PRIMARY KEY(x,y,z)) WITHOUT ROWID;
        CREATE INDEX pending ON blocks(nf) WHERE nf>0;
        CREATE TABLE deferred(x INTEGER, y INTEGER, z INTEGER, d INTEGER, reason TEXT,
                              PRIMARY KEY(x,y,z,d)) WITHOUT ROWID;
    """)
    db.close()
    # This full map is an independent test oracle, never used by apply_batch.
    truth = {}

    def check(updates, expected=None):
        apply_batch(path, updates)
        truth.update(updates)
        reference = {g for g, s in truth.items() if s == FREE and
                     any(truth.get(p, UNKNOWN) == UNKNOWN for p in neighbors(g))}
        actual = read_index(path)
        assert actual == reference, actual ^ reference
        if expected is not None:
            assert actual == expected, actual
            print(sorted(actual))

    a, b, c, end = [(x, 8, 8) for x in (15, -17, 16, 17)]
    initial = {a: FREE, b: FREE}
    for g in (a, b):
        initial.update({p: OCCUPIED for p in neighbors(g) if p[0] <= g[0]})
    check(initial, {a, b})
    check({}, {a, b})  # All pages evicted, no new observations.
    check({c: FREE, **{p: OCCUPIED for p in neighbors(c) if p[0] == c[0]}}, {b, c})
    check({end: OCCUPIED}, {b})
    check({}, {b})
    check({c: UNKNOWN}, {a, b})  # Explicit evidence correction.

    # a has +x (d=1) and +y (d=3) faces. Defer only +y and close +x.
    north = (15, 9, 8)
    check({north: UNKNOWN}, {a, b})
    db = sqlite3.connect(path)
    with db:
        db.execute("INSERT INTO deferred VALUES(?,?,?,?,?)", (*a, 3, "occluded"))
    db.close()

    def deferred():
        db = sqlite3.connect(path)
        try:
            return db.execute("SELECT * FROM deferred").fetchall()
        finally:
            db.close()

    check({c: OCCUPIED}, {a, b})
    assert deferred() == [(*a, 3, "occluded")]
    check({north: FREE}, {b, north})
    assert not deferred()
    check({north: UNKNOWN}, {a, b})
    assert not deferred()
    rng = random.Random(42)
    for _ in range(100):
        check({tuple(rng.randrange(-18, 19) for _ in range(3)): rng.randrange(3)
               for _ in range(32)})
    print("PASS: 10 deterministic and 100 randomized batches")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        run(Path(folder) / "history.sqlite")
