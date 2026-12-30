"""Display-only telemetry. Keep signed board data unchanged for control and CSV."""
from collections import deque


def speed_plot(rows,window_ms):
    """Measure speed over elapsed time. Keep original samples and gaps intact."""
    if not window_ms or not rows or rows[-1][1]!='v':
        return rows
    result=[]
    first=0
    for i,row in enumerate(rows):
        if i and (row[0]!=rows[i-1][0] or not 0<row[2]-rows[i-1][2]<=80):
            first=i
        while first<i and row[2]-rows[first+1][2]>=window_ms:
            first+=1
        old=rows[first]
        elapsed=row[2]-old[2]
        if elapsed:
            sample=list(row)
            sample[7:9]=[(row[k]-old[k])*1000/(6*elapsed) for k in (5,6)]
            result.append(sample)
        else:
            result.append(row)
    return result


def angle_error(row):
    sign = -1 if row[1] == 'h' and row[4] < 0 else 1
    return row[5] - sign * row[6]


def dashboard(op, row):
    """Return dual readouts, unit and clockwise dial rotations in degrees."""
    index, unit, span = {'v': (7, 'RPM', 200), 'i': (9, 'mA', 100)}.get(op, (5, '°', None))
    if not row or row[1] != op:
        return None, unit, None
    values = tuple(row[index:index+2])
    # Qt rotates clockwise. Positive physical shaft motion is counterclockwise.
    rotations = tuple(-v if span is None else 135 * max(-1, min(1, v/span)) for v in values)
    return values, unit, rotations


class Resistance:
    """Estimate the resisting side, never command a motor or latch a board fault."""
    def __init__(self):
        self.samples = deque()
        self.axis = None

    def reset(self):
        self.samples.clear()
        self.axis = None

    def update(self, row):
        if row[1] != 'h' or row[3] != 2 or row[14]:
            self.reset()
            return
        q = self.samples
        if q and (q[-1][0] != row[0] or not 0 < row[2]-q[-1][2] <= 80):
            self.reset()
        q.append(row)
        while row[2]-q[0][2] > 160:
            q.popleft()
        gap = abs(angle_error(row))
        limit = abs(row[4])
        # Keep the identified side while both hands are stationary under load.
        if self.axis is not None:
            i = self.axis
            if gap < 2 or abs(row[11+i]) < .35*limit or abs(row[7+i]) > 10:
                self.axis = None
        if len(q) < 5 or row[2]-q[0][2] < 110 or gap < 4:
            return
        for i in (0, 1):
            # Both currents rise together. Require a near-stationary shaft and
            # growing separation caused by the other shaft moving away.
            positions = [r[5+i] for r in q]
            if max(positions)-min(positions) > 2.5 or gap-abs(angle_error(q[0])) < 3:
                continue
            loaded = sum(abs(r[11+i]) >= .60*limit and
                         r[9+i]*r[11+i] > 0 and abs(r[9+i]) >= .45*limit and
                         abs(r[7+i]) < 6 for r in q)
            if loaded >= .7*len(q):
                self.axis = i
                return
